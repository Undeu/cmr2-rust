//! Chaîne DSP temps réel « Profil de Micro » par caméra ([`AudioCameraProfile`]).
//!
//! Placé entre la sortie Audio HDR linéaire de Steam Audio (`1.0 = 100 dB SPL`) et
//! le gain de volume utilisateur (`* smoothed_volume`), ce module applique :
//! 1. Pré-filtre / couplage acoustique (HPF 2e ordre + filtres habitacle en `Cockpit`),
//! 2. AGC + compresseur lié multicanal avec *noise floor gate*,
//! 3. Saturation douce C¹ de capsule / préampli + DC blocker 1er ordre (~20 Hz),
//! 4. Post-EQ de bande passante (LPF 2e ordre + peaking EQ) & largeur stéréo,
//! 5. *Output trim* & limiteur de sécurité strict `< 0.99`.
//!
//! Contraintes temps réel : zéro allocation heap, zéro verrou, zéro `NaN`/`Inf`.

use std::f32::consts::PI;

use super::calibration;

/// Nombre maximal de canaux WASAPI pris en charge (jusqu'à 7.1).
pub(super) const MAX_CHANNELS: usize = 8;

/// Nombre de frames entre deux recalculs de coefficients de biquads durant une transition.
const COEFF_UPDATE_INTERVAL: u32 = 32;

/// Constante de temps de transition douce entre deux profils (en secondes).
const PROFILE_TRANSITION_TC_S: f32 = 0.070;

/// Seuil inférieur du *noise floor gate* en dB SPL (en dessous : retour vers 0 dB de boost).
const NOISE_FLOOR_LOW_SPL_DB: f32 = 35.0;

/// Seuil supérieur du *noise floor gate* en dB SPL (au-dessus : AGC pleinement actif).
const NOISE_FLOOR_HIGH_SPL_DB: f32 = 42.0;

/// Fréquence de coupure du DC blocker placé après la saturation asymétrique.
const DC_BLOCKER_HZ: f32 = 20.0;

/// Profil de microphone virtuel associé à la caméra active.
#[repr(u32)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(in crate::drive) enum AudioCameraProfile {
    /// Caméra poursuite (loin / proche) ou caméra libre : large bande hi-fi.
    #[default]
    Exterior = 0,
    /// Vue cockpit : chaleur habitacle et aigus extérieurs légèrement filtrés.
    Cockpit = 1,
    /// Caméras capot / pare-chocs / vue arrière externe : capsule action-cam.
    Onboard = 2,
    /// Caméra TV replay, trackside ou arrivée fixe : micro caméscope années 2000.
    ReplayTv = 3,
}

impl AudioCameraProfile {
    /// Convertit un entier issu d'un `AtomicU32` vers un profil valide.
    #[inline]
    pub(super) fn from_u32(value: u32) -> Self {
        match value {
            1 => Self::Cockpit,
            2 => Self::Onboard,
            3 => Self::ReplayTv,
            _ => Self::Exterior,
        }
    }
}

/// Instantané léger sans allocation de l'état DSP courant (pour l'audit offline `AUD-04`).
#[derive(Clone, Copy, Debug, Default)]
#[allow(dead_code)]
pub(super) struct CameraDspSnapshot {
    pub(super) profile: AudioCameraProfile,
    pub(super) agc_gain_db: f32,
    pub(super) comp_gain_db: f32,
    pub(super) sat_active: bool,
    pub(super) env_spl_db: f32,
}

/// Jeu de paramètres acoustiques et dynamiques d'un profil de micro.
#[derive(Clone, Copy, Debug)]
struct ProfileParams {
    hpf_hz: f32,
    lpf_hz: f32,
    low_shelf_hz: f32,
    low_shelf_db: f32,
    high_shelf_hz: f32,
    high_shelf_db: f32,
    peak_hz: f32,
    peak_q: f32,
    peak_db: f32,
    agc_target_spl_db: f32,
    agc_max_boost_db: f32,
    agc_attack_ms: f32,
    agc_release_ms: f32,
    comp_threshold_spl_db: f32,
    comp_ratio: f32,
    comp_knee_db: f32,
    comp_attack_ms: f32,
    comp_release_ms: f32,
    sat_drive: f32,
    sat_knee: f32,
    sat_asymmetry: f32,
    stereo_width: f32,
    output_trim: f32,
}

impl ProfileParams {
    const fn for_profile(profile: AudioCameraProfile) -> Self {
        match profile {
            AudioCameraProfile::Exterior => Self {
                hpf_hz: 28.0,
                lpf_hz: 18_000.0,
                low_shelf_hz: 160.0,
                low_shelf_db: 0.0,
                high_shelf_hz: 2_400.0,
                high_shelf_db: 0.0,
                peak_hz: 2_000.0,
                peak_q: 1.0,
                peak_db: 0.0,
                agc_target_spl_db: 84.0,
                agc_max_boost_db: 4.0,
                agc_attack_ms: 12.0,
                agc_release_ms: 450.0,
                comp_threshold_spl_db: 116.0,
                comp_ratio: 3.0,
                comp_knee_db: 8.0,
                comp_attack_ms: 6.0,
                comp_release_ms: 160.0,
                sat_drive: 0.085,
                sat_knee: 0.82,
                sat_asymmetry: 0.01,
                stereo_width: 1.0,
                output_trim: 0.84,
            },
            AudioCameraProfile::Cockpit => Self {
                hpf_hz: 32.0,
                lpf_hz: 11_500.0,
                low_shelf_hz: 160.0,
                low_shelf_db: 2.5,
                high_shelf_hz: 2_400.0,
                high_shelf_db: -3.5,
                peak_hz: 1_800.0,
                peak_q: 1.0,
                peak_db: 0.0,
                agc_target_spl_db: 84.0,
                agc_max_boost_db: 4.0,
                agc_attack_ms: 15.0,
                agc_release_ms: 500.0,
                comp_threshold_spl_db: 112.0,
                comp_ratio: 3.5,
                comp_knee_db: 8.0,
                comp_attack_ms: 6.0,
                comp_release_ms: 150.0,
                sat_drive: 0.12,
                sat_knee: 0.78,
                sat_asymmetry: 0.02,
                stereo_width: 1.0,
                output_trim: 0.84,
            },
            AudioCameraProfile::Onboard => Self {
                hpf_hz: 130.0,
                lpf_hz: 13_500.0,
                low_shelf_hz: 160.0,
                low_shelf_db: 0.0,
                high_shelf_hz: 2_400.0,
                high_shelf_db: 0.0,
                peak_hz: 2_800.0,
                peak_q: 1.0,
                peak_db: 2.0,
                agc_target_spl_db: 86.0,
                agc_max_boost_db: 5.0,
                agc_attack_ms: 8.0,
                agc_release_ms: 400.0,
                comp_threshold_spl_db: 108.0,
                comp_ratio: 4.0,
                comp_knee_db: 8.0,
                comp_attack_ms: 4.0,
                comp_release_ms: 110.0,
                sat_drive: 0.155,
                sat_knee: 0.70,
                sat_asymmetry: 0.03,
                stereo_width: 1.0,
                output_trim: 0.80,
            },
            AudioCameraProfile::ReplayTv => Self {
                hpf_hz: 165.0,
                lpf_hz: 6_300.0,
                low_shelf_hz: 160.0,
                low_shelf_db: 0.0,
                high_shelf_hz: 2_400.0,
                high_shelf_db: 0.0,
                peak_hz: 2_000.0,
                peak_q: 1.1,
                peak_db: 2.5,
                agc_target_spl_db: 95.0,
                agc_max_boost_db: 22.0,
                agc_attack_ms: 10.0,
                agc_release_ms: 600.0,
                comp_threshold_spl_db: 100.0,
                comp_ratio: 6.0,
                comp_knee_db: 8.0,
                comp_attack_ms: 3.0,
                comp_release_ms: 100.0,
                sat_drive: 0.63,
                sat_knee: 0.62,
                sat_asymmetry: 0.05,
                stereo_width: 0.42,
                output_trim: 0.82,
            },
        }
    }

    fn lerp_toward(&mut self, target: &Self, alpha: f32) {
        self.hpf_hz += (target.hpf_hz - self.hpf_hz) * alpha;
        self.lpf_hz += (target.lpf_hz - self.lpf_hz) * alpha;
        self.low_shelf_hz += (target.low_shelf_hz - self.low_shelf_hz) * alpha;
        self.low_shelf_db += (target.low_shelf_db - self.low_shelf_db) * alpha;
        self.high_shelf_hz += (target.high_shelf_hz - self.high_shelf_hz) * alpha;
        self.high_shelf_db += (target.high_shelf_db - self.high_shelf_db) * alpha;
        self.peak_hz += (target.peak_hz - self.peak_hz) * alpha;
        self.peak_q += (target.peak_q - self.peak_q) * alpha;
        self.peak_db += (target.peak_db - self.peak_db) * alpha;
        self.agc_target_spl_db += (target.agc_target_spl_db - self.agc_target_spl_db) * alpha;
        self.agc_max_boost_db += (target.agc_max_boost_db - self.agc_max_boost_db) * alpha;
        self.agc_attack_ms += (target.agc_attack_ms - self.agc_attack_ms) * alpha;
        self.agc_release_ms += (target.agc_release_ms - self.agc_release_ms) * alpha;
        self.comp_threshold_spl_db +=
            (target.comp_threshold_spl_db - self.comp_threshold_spl_db) * alpha;
        self.comp_ratio += (target.comp_ratio - self.comp_ratio) * alpha;
        self.comp_knee_db += (target.comp_knee_db - self.comp_knee_db) * alpha;
        self.comp_attack_ms += (target.comp_attack_ms - self.comp_attack_ms) * alpha;
        self.comp_release_ms += (target.comp_release_ms - self.comp_release_ms) * alpha;
        self.sat_drive += (target.sat_drive - self.sat_drive) * alpha;
        self.sat_knee += (target.sat_knee - self.sat_knee) * alpha;
        self.sat_asymmetry += (target.sat_asymmetry - self.sat_asymmetry) * alpha;
        self.stereo_width += (target.stereo_width - self.stereo_width) * alpha;
        self.output_trim += (target.output_trim - self.output_trim) * alpha;
    }
}

/// Filtre biquad en forme directe II transposée, stable à toutes les fréquences usuelles.
#[derive(Clone, Copy, Debug)]
struct BiquadCoeffs {
    b0: f32,
    b1: f32,
    b2: f32,
    a1: f32,
    a2: f32,
}

impl Default for BiquadCoeffs {
    fn default() -> Self {
        Self::identity()
    }
}

impl BiquadCoeffs {
    const fn identity() -> Self {
        Self {
            b0: 1.0,
            b1: 0.0,
            b2: 0.0,
            a1: 0.0,
            a2: 0.0,
        }
    }

    fn highpass(sample_rate: f32, cutoff_hz: f32) -> Self {
        let sr = sample_rate.max(8_000.0);
        let fc = cutoff_hz.clamp(10.0, 0.45 * sr);
        let w0 = 2.0 * PI * fc / sr;
        let (sin_w0, cos_w0) = w0.sin_cos();
        let q = std::f32::consts::FRAC_1_SQRT_2;
        let alpha = sin_w0 / (2.0 * q);
        let a0_inv = 1.0 / (1.0 + alpha);
        Self {
            b0: ((1.0 + cos_w0) * 0.5) * a0_inv,
            b1: (-(1.0 + cos_w0)) * a0_inv,
            b2: ((1.0 + cos_w0) * 0.5) * a0_inv,
            a1: (-2.0 * cos_w0) * a0_inv,
            a2: (1.0 - alpha) * a0_inv,
        }
    }

    fn lowpass(sample_rate: f32, cutoff_hz: f32) -> Self {
        let sr = sample_rate.max(8_000.0);
        let fc = cutoff_hz.clamp(100.0, 0.45 * sr);
        let w0 = 2.0 * PI * fc / sr;
        let (sin_w0, cos_w0) = w0.sin_cos();
        let q = std::f32::consts::FRAC_1_SQRT_2;
        let alpha = sin_w0 / (2.0 * q);
        let a0_inv = 1.0 / (1.0 + alpha);
        Self {
            b0: ((1.0 - cos_w0) * 0.5) * a0_inv,
            b1: (1.0 - cos_w0) * a0_inv,
            b2: ((1.0 - cos_w0) * 0.5) * a0_inv,
            a1: (-2.0 * cos_w0) * a0_inv,
            a2: (1.0 - alpha) * a0_inv,
        }
    }

    fn peaking(sample_rate: f32, center_hz: f32, q: f32, gain_db: f32) -> Self {
        if gain_db.abs() < 0.01 {
            return Self::identity();
        }
        let sr = sample_rate.max(8_000.0);
        let fc = center_hz.clamp(20.0, 0.45 * sr);
        let a = 10.0_f32.powf(gain_db * 0.025);
        let w0 = 2.0 * PI * fc / sr;
        let (sin_w0, cos_w0) = w0.sin_cos();
        let alpha = sin_w0 / (2.0 * q.max(0.2));
        let a0_inv = 1.0 / (1.0 + alpha / a);
        Self {
            b0: (1.0 + alpha * a) * a0_inv,
            b1: (-2.0 * cos_w0) * a0_inv,
            b2: (1.0 - alpha * a) * a0_inv,
            a1: (-2.0 * cos_w0) * a0_inv,
            a2: (1.0 - alpha / a) * a0_inv,
        }
    }

    fn low_shelf(sample_rate: f32, cutoff_hz: f32, gain_db: f32) -> Self {
        if gain_db.abs() < 0.01 {
            return Self::identity();
        }
        let sr = sample_rate.max(8_000.0);
        let fc = cutoff_hz.clamp(20.0, 0.45 * sr);
        let a = 10.0_f32.powf(gain_db * 0.025);
        let w0 = 2.0 * PI * fc / sr;
        let (sin_w0, cos_w0) = w0.sin_cos();
        let slope_term = 2.0 * a.sqrt() * sin_w0 * std::f32::consts::FRAC_1_SQRT_2;
        let a0_inv = 1.0 / ((a + 1.0) + (a - 1.0) * cos_w0 + slope_term);
        Self {
            b0: (a * ((a + 1.0) - (a - 1.0) * cos_w0 + slope_term)) * a0_inv,
            b1: (2.0 * a * ((a - 1.0) - (a + 1.0) * cos_w0)) * a0_inv,
            b2: (a * ((a + 1.0) - (a - 1.0) * cos_w0 - slope_term)) * a0_inv,
            a1: (-2.0 * ((a - 1.0) + (a + 1.0) * cos_w0)) * a0_inv,
            a2: ((a + 1.0) + (a - 1.0) * cos_w0 - slope_term) * a0_inv,
        }
    }

    fn high_shelf(sample_rate: f32, cutoff_hz: f32, gain_db: f32) -> Self {
        if gain_db.abs() < 0.01 {
            return Self::identity();
        }
        let sr = sample_rate.max(8_000.0);
        let fc = cutoff_hz.clamp(20.0, 0.45 * sr);
        let a = 10.0_f32.powf(gain_db * 0.025);
        let w0 = 2.0 * PI * fc / sr;
        let (sin_w0, cos_w0) = w0.sin_cos();
        let slope_term = 2.0 * a.sqrt() * sin_w0 * std::f32::consts::FRAC_1_SQRT_2;
        let a0_inv = 1.0 / ((a + 1.0) - (a - 1.0) * cos_w0 + slope_term);
        Self {
            b0: (a * ((a + 1.0) + (a - 1.0) * cos_w0 + slope_term)) * a0_inv,
            b1: (-2.0 * a * ((a - 1.0) + (a + 1.0) * cos_w0)) * a0_inv,
            b2: (a * ((a + 1.0) + (a - 1.0) * cos_w0 - slope_term)) * a0_inv,
            a1: (2.0 * ((a - 1.0) - (a + 1.0) * cos_w0)) * a0_inv,
            a2: ((a + 1.0) - (a - 1.0) * cos_w0 - slope_term) * a0_inv,
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
struct BiquadState {
    z1: f32,
    z2: f32,
}

impl BiquadState {
    #[inline]
    fn reset(&mut self) {
        self.z1 = 0.0;
        self.z2 = 0.0;
    }

    #[inline]
    fn process(&mut self, x: f32, c: &BiquadCoeffs) -> f32 {
        let input = if x.is_finite() { x } else { 0.0 };
        let y = c.b0 * input + self.z1;
        self.z1 = c.b1 * input - c.a1 * y + self.z2;
        self.z2 = c.b2 * input - c.a2 * y;
        if y.is_finite() && self.z1.is_finite() && self.z2.is_finite() {
            y
        } else {
            self.reset();
            0.0
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
struct DcBlockerState {
    prev_x: f32,
    prev_y: f32,
}

impl DcBlockerState {
    #[inline]
    fn reset(&mut self) {
        self.prev_x = 0.0;
        self.prev_y = 0.0;
    }

    #[inline]
    fn process(&mut self, x: f32, r: f32) -> f32 {
        let input = if x.is_finite() { x } else { 0.0 };
        let y = input - self.prev_x + r * self.prev_y;
        self.prev_x = input;
        if y.is_finite() {
            self.prev_y = y;
            y
        } else {
            self.reset();
            0.0
        }
    }
}

#[inline]
fn coeff_from_ms(sample_rate: f32, ms: f32) -> f32 {
    let tc_s = (ms * 0.001).max(0.000_5);
    1.0 - (-1.0 / (tc_s * sample_rate.max(8_000.0))).exp()
}

/// Saturation douce C¹ avec asymétrie paire légère.
///
/// Linéaire tant que `|x * drive| <= knee`, puis compression rationnelle continue
/// en valeur et en dérivée au-dessus du genou.
#[inline]
fn soft_saturate(x: f32, drive: f32, knee: f32, asymmetry: f32) -> (f32, bool) {
    let u = x * drive;
    let k = knee.clamp(0.2, 0.95);
    let a = u.abs();
    if a <= k {
        return (u, false);
    }
    let excess = a - k;
    let h_scale = if u >= 0.0 {
        1.0 - asymmetry
    } else {
        1.0 + asymmetry
    };
    let headroom = ((1.0 - k) * h_scale).max(0.05);
    let y = u.signum() * (k + headroom * excess / (headroom + excess));
    (y, true)
}

/// Limiteur de sécurité final strictement borné sous `0.99` (asymptote `0.985`).
#[inline]
fn safety_limit(sample: f32) -> f32 {
    if !sample.is_finite() {
        return 0.0;
    }
    let excess = (sample.abs() - 0.85).max(0.0);
    if excess == 0.0 {
        sample
    } else {
        sample.signum() * (0.85 + 0.135 * excess / (0.135 + excess))
    }
}

/// Processeur DSP de microphone virtuel multicanal (sans allocation).
pub(super) struct CameraDsp {
    sample_rate: f32,
    profile: AudioCameraProfile,
    current: ProfileParams,
    target: ProfileParams,
    transition_alpha: f32,
    transition_frames: u32,
    coeff_countdown: u32,

    hpf_coeffs: BiquadCoeffs,
    low_shelf_coeffs: BiquadCoeffs,
    high_shelf_coeffs: BiquadCoeffs,
    lpf_coeffs: BiquadCoeffs,
    peak_coeffs: BiquadCoeffs,
    low_shelf_active: bool,
    high_shelf_active: bool,
    peak_active: bool,
    dc_r: f32,

    hpf_state: [BiquadState; MAX_CHANNELS],
    low_shelf_state: [BiquadState; MAX_CHANNELS],
    high_shelf_state: [BiquadState; MAX_CHANNELS],
    lpf_state: [BiquadState; MAX_CHANNELS],
    peak_state: [BiquadState; MAX_CHANNELS],
    dc_state: [DcBlockerState; MAX_CHANNELS],

    agc_env_rms: f32,
    agc_gain_db: f32,
    comp_gain_db: f32,
    agc_attack_coeff: f32,
    agc_release_coeff: f32,
    comp_attack_coeff: f32,
    comp_release_coeff: f32,

    last_sat_active: bool,
    last_env_spl_db: f32,
}

impl CameraDsp {
    pub(super) fn new(sample_rate: f32) -> Self {
        let profile = AudioCameraProfile::Exterior;
        let params = ProfileParams::for_profile(profile);
        let sr = sample_rate.max(8_000.0);
        let mut dsp = Self {
            sample_rate: sr,
            profile,
            current: params,
            target: params,
            transition_alpha: 0.0,
            transition_frames: 0,
            coeff_countdown: 0,
            hpf_coeffs: BiquadCoeffs::identity(),
            low_shelf_coeffs: BiquadCoeffs::identity(),
            high_shelf_coeffs: BiquadCoeffs::identity(),
            lpf_coeffs: BiquadCoeffs::identity(),
            peak_coeffs: BiquadCoeffs::identity(),
            low_shelf_active: false,
            high_shelf_active: false,
            peak_active: false,
            dc_r: 0.997,
            hpf_state: [BiquadState::default(); MAX_CHANNELS],
            low_shelf_state: [BiquadState::default(); MAX_CHANNELS],
            high_shelf_state: [BiquadState::default(); MAX_CHANNELS],
            lpf_state: [BiquadState::default(); MAX_CHANNELS],
            peak_state: [BiquadState::default(); MAX_CHANNELS],
            dc_state: [DcBlockerState::default(); MAX_CHANNELS],
            agc_env_rms: 0.0,
            agc_gain_db: 0.0,
            comp_gain_db: 0.0,
            agc_attack_coeff: 0.0,
            agc_release_coeff: 0.0,
            comp_attack_coeff: 0.0,
            comp_release_coeff: 0.0,
            last_sat_active: false,
            last_env_spl_db: 0.0,
        };
        dsp.recompute_rate_coeffs();
        dsp.recompute_filter_coeffs();
        dsp
    }

    pub(super) fn set_sample_rate(&mut self, sample_rate: f32) {
        let sr = sample_rate.max(8_000.0);
        if (sr - self.sample_rate).abs() < 1.0 {
            return;
        }
        self.sample_rate = sr;
        self.recompute_rate_coeffs();
        self.recompute_filter_coeffs();
        self.reset_filter_states();
    }

    /// Change le profil cible avec une transition douce (~70 ms) sans clic.
    pub(super) fn set_profile(&mut self, profile: AudioCameraProfile) {
        if profile == self.profile {
            return;
        }
        self.profile = profile;
        self.target = ProfileParams::for_profile(profile);
        // Environ 5 constantes de temps (99.3 % de convergence).
        self.transition_frames = (PROFILE_TRANSITION_TC_S * 5.0 * self.sample_rate).round() as u32;
        self.coeff_countdown = 0;
    }

    /// Sur changement de plan franc (ex. coupe TV replay), applique immédiatement le profil
    /// et réinitialise l'enveloppe AGC pour ne pas traîner le gain du plan précédent.
    pub(super) fn on_cut(&mut self, profile: AudioCameraProfile) {
        self.profile = profile;
        let params = ProfileParams::for_profile(profile);
        self.current = params;
        self.target = params;
        self.transition_frames = 0;
        self.coeff_countdown = 0;
        self.agc_env_rms = 0.0;
        self.agc_gain_db = 0.0;
        self.comp_gain_db = 0.0;
        self.last_sat_active = false;
        self.last_env_spl_db = 0.0;
        self.reset_filter_states();
        self.recompute_dynamics_coeffs();
        self.recompute_filter_coeffs();
    }

    /// Retourne un instantané sans allocation de l'état courant du DSP.
    #[allow(dead_code)]
    pub(super) fn snapshot(&self) -> CameraDspSnapshot {
        CameraDspSnapshot {
            profile: self.profile,
            agc_gain_db: self.agc_gain_db,
            comp_gain_db: self.comp_gain_db,
            sat_active: self.last_sat_active,
            env_spl_db: self.last_env_spl_db,
        }
    }

    fn reset_filter_states(&mut self) {
        for ch in 0..MAX_CHANNELS {
            self.hpf_state[ch].reset();
            self.low_shelf_state[ch].reset();
            self.high_shelf_state[ch].reset();
            self.lpf_state[ch].reset();
            self.peak_state[ch].reset();
            self.dc_state[ch].reset();
        }
    }

    fn recompute_rate_coeffs(&mut self) {
        let block_dt = COEFF_UPDATE_INTERVAL as f32 / self.sample_rate;
        self.transition_alpha = 1.0 - (-block_dt / PROFILE_TRANSITION_TC_S).exp();
        self.dc_r = (-2.0 * PI * DC_BLOCKER_HZ / self.sample_rate)
            .exp()
            .clamp(0.5, 0.9999);
        self.recompute_dynamics_coeffs();
    }

    fn recompute_dynamics_coeffs(&mut self) {
        self.agc_attack_coeff = coeff_from_ms(self.sample_rate, self.current.agc_attack_ms);
        self.agc_release_coeff = coeff_from_ms(self.sample_rate, self.current.agc_release_ms);
        self.comp_attack_coeff = coeff_from_ms(self.sample_rate, self.current.comp_attack_ms);
        self.comp_release_coeff = coeff_from_ms(self.sample_rate, self.current.comp_release_ms);
    }

    fn recompute_filter_coeffs(&mut self) {
        self.hpf_coeffs = BiquadCoeffs::highpass(self.sample_rate, self.current.hpf_hz);
        self.low_shelf_active = self.current.low_shelf_db.abs() >= 0.01;
        self.low_shelf_coeffs = if self.low_shelf_active {
            BiquadCoeffs::low_shelf(
                self.sample_rate,
                self.current.low_shelf_hz,
                self.current.low_shelf_db,
            )
        } else {
            BiquadCoeffs::identity()
        };
        self.high_shelf_active = self.current.high_shelf_db.abs() >= 0.01;
        self.high_shelf_coeffs = if self.high_shelf_active {
            BiquadCoeffs::high_shelf(
                self.sample_rate,
                self.current.high_shelf_hz,
                self.current.high_shelf_db,
            )
        } else {
            BiquadCoeffs::identity()
        };
        self.lpf_coeffs = BiquadCoeffs::lowpass(self.sample_rate, self.current.lpf_hz);
        self.peak_active = self.current.peak_db.abs() >= 0.01;
        self.peak_coeffs = if self.peak_active {
            BiquadCoeffs::peaking(
                self.sample_rate,
                self.current.peak_hz,
                self.current.peak_q,
                self.current.peak_db,
            )
        } else {
            BiquadCoeffs::identity()
        };
    }

    /// Traite une frame audio multicanale en place (sans allocation ni verrou).
    pub(super) fn process_frame(&mut self, frame: &mut [f32; MAX_CHANNELS], channels: usize) {
        let active = channels.min(MAX_CHANNELS);
        if active == 0 {
            return;
        }

        // Transition douce des paramètres lors d'un changement de profil en roulage.
        if self.transition_frames > 0 {
            if self.coeff_countdown == 0 {
                self.current.lerp_toward(&self.target, self.transition_alpha);
                self.recompute_dynamics_coeffs();
                self.recompute_filter_coeffs();
                self.coeff_countdown = COEFF_UPDATE_INTERVAL;
            }
            self.coeff_countdown = self.coeff_countdown.saturating_sub(1);
            self.transition_frames = self.transition_frames.saturating_sub(1);
            if self.transition_frames == 0 {
                self.current = self.target;
                self.recompute_dynamics_coeffs();
                self.recompute_filter_coeffs();
            }
        }

        // 1. Sanitisation + Pré-filtre / Couplage acoustique (HPF + habitacle).
        let mut sum_sq = 0.0_f32;
        let mut peak = 0.0_f32;
        for ch in 0..active {
            let raw = if frame[ch].is_finite() {
                frame[ch]
            } else {
                0.0
            };
            let mut s = self.hpf_state[ch].process(raw, &self.hpf_coeffs);
            if self.low_shelf_active {
                s = self.low_shelf_state[ch].process(s, &self.low_shelf_coeffs);
            }
            if self.high_shelf_active {
                s = self.high_shelf_state[ch].process(s, &self.high_shelf_coeffs);
            }
            frame[ch] = s;
            sum_sq += s * s;
            peak = peak.max(s.abs());
        }

        // 2. AGC + Compresseur lié multicanal (même gain sur tous les canaux actifs).
        let rms = (sum_sq / active as f32).sqrt();
        let env_coeff = if rms > self.agc_env_rms {
            self.agc_attack_coeff
        } else {
            self.agc_release_coeff
        };
        self.agc_env_rms += (rms - self.agc_env_rms) * env_coeff;
        if !self.agc_env_rms.is_finite() {
            self.agc_env_rms = 0.0;
        }
        let env_spl_db = calibration::linear_to_spl(self.agc_env_rms);
        self.last_env_spl_db = env_spl_db;

        let gate = ((env_spl_db - NOISE_FLOOR_LOW_SPL_DB)
            / (NOISE_FLOOR_HIGH_SPL_DB - NOISE_FLOOR_LOW_SPL_DB))
            .clamp(0.0, 1.0);
        let desired_boost_db =
            (self.current.agc_target_spl_db - env_spl_db).clamp(0.0, self.current.agc_max_boost_db);
        let target_agc_db = desired_boost_db * gate;
        let agc_smooth = if target_agc_db < self.agc_gain_db {
            self.agc_attack_coeff
        } else {
            self.agc_release_coeff
        };
        self.agc_gain_db += (target_agc_db - self.agc_gain_db) * agc_smooth;
        if !self.agc_gain_db.is_finite() || self.agc_gain_db.abs() < 1e-6 {
            self.agc_gain_db = 0.0;
        }

        let post_agc_spl_db = calibration::linear_to_spl(peak) + self.agc_gain_db;
        let thresh = self.current.comp_threshold_spl_db;
        let knee = self.current.comp_knee_db.max(0.5);
        let ratio = self.current.comp_ratio.max(1.0);
        let over = post_agc_spl_db - thresh;
        let target_comp_db = if 2.0 * over < -knee {
            0.0
        } else if 2.0 * over > knee {
            -over * (1.0 - 1.0 / ratio)
        } else {
            let x = over + 0.5 * knee;
            -(1.0 - 1.0 / ratio) * (x * x) / (2.0 * knee)
        };
        let comp_smooth = if target_comp_db < self.comp_gain_db {
            self.comp_attack_coeff
        } else {
            self.comp_release_coeff
        };
        self.comp_gain_db += (target_comp_db - self.comp_gain_db) * comp_smooth;
        if !self.comp_gain_db.is_finite() {
            self.comp_gain_db = 0.0;
        }

        let dyn_gain = calibration::db_to_linear(self.agc_gain_db + self.comp_gain_db);

        // 3. Saturation douce de capsule + 4. Post-EQ (LPF + peaking).
        let drive = self.current.sat_drive;
        let sat_knee = self.current.sat_knee;
        let asym = self.current.sat_asymmetry;
        let dc_r = self.dc_r;
        let mut sat_active = false;
        for ch in 0..active {
            let gained = frame[ch] * dyn_gain;
            let (sat, hit) = soft_saturate(gained, drive, sat_knee, asym);
            sat_active |= hit;
            let lp = self.lpf_state[ch].process(sat, &self.lpf_coeffs);
            frame[ch] = if self.peak_active {
                self.peak_state[ch].process(lp, &self.peak_coeffs)
            } else {
                lp
            };
        }
        self.last_sat_active = sat_active;

        // 4b. Largeur stéréo (image Steam Audio / HRTF intacte quand stereo_width == 1.0).
        let width = self.current.stereo_width;
        if active >= 2 && width < 0.9999 {
            apply_ms_width(&mut frame[0..2], width);
            if active >= 6 {
                apply_ms_width(&mut frame[4..6], width);
            }
            if active >= 8 {
                apply_ms_width(&mut frame[6..8], width);
            }
        }

        // 5. Output trim, limiteur de sécurité strict < 0.99 et DC blocker final.
        let trim = self.current.output_trim;
        for ch in 0..active {
            let limited = safety_limit(frame[ch] * trim);
            let dc_free = self.dc_state[ch].process(limited, dc_r);
            frame[ch] = safety_limit(dc_free);
        }
    }
}

#[inline]
fn apply_ms_width(pair: &mut [f32], width: f32) {
    let l = pair[0];
    let r = pair[1];
    let mid = 0.5 * (l + r);
    let side = 0.5 * (l - r) * width;
    pair[0] = mid + side;
    pair[1] = mid - side;
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Instant;

    fn measure_sine_rms_db(profile: AudioCameraProfile, sr: f32, freq_hz: f32, amp: f32) -> f32 {
        let mut dsp = CameraDsp::new(sr);
        dsp.on_cut(profile);
        let total = (sr * 0.6) as usize;
        let skip = (sr * 0.3) as usize;
        let mut sum_sq = 0.0_f64;
        let mut count = 0usize;
        for i in 0..total {
            let x = amp * (2.0 * PI * freq_hz * i as f32 / sr).sin();
            let mut frame = [x, x, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
            dsp.process_frame(&mut frame, 2);
            if i >= skip {
                sum_sq += (frame[0] as f64) * (frame[0] as f64);
                count += 1;
            }
        }
        let rms = (sum_sq / count as f64).sqrt() as f32;
        calibration::linear_to_db(rms)
    }

    #[test]
    fn frequency_response_matches_camera_profiles() {
        let sr = 48_000.0;
        // Utilise une amplitude modérée (0.25) pour mesurer la courbe linéaire sans saturation.
        let tv_60 = measure_sine_rms_db(AudioCameraProfile::ReplayTv, sr, 60.0, 0.25);
        let tv_1k = measure_sine_rms_db(AudioCameraProfile::ReplayTv, sr, 1_000.0, 0.25);
        let tv_14k = measure_sine_rms_db(AudioCameraProfile::ReplayTv, sr, 14_000.0, 0.25);
        assert!(
            tv_1k - tv_60 > 10.0,
            "ReplayTv should attenuate 60 Hz by >10 dB vs 1 kHz (got {:.2} dB)",
            tv_1k - tv_60
        );
        assert!(
            tv_1k - tv_14k > 12.0,
            "ReplayTv should attenuate 14 kHz by >12 dB vs 1 kHz (got {:.2} dB)",
            tv_1k - tv_14k
        );

        let ext_1k = measure_sine_rms_db(AudioCameraProfile::Exterior, sr, 1_000.0, 0.25);
        for freq in [80.0_f32, 250.0, 1_000.0, 4_000.0, 10_000.0] {
            let db = measure_sine_rms_db(AudioCameraProfile::Exterior, sr, freq, 0.25);
            let diff = db - ext_1k;
            assert!(
                diff.abs() <= 1.5,
                "Exterior response at {freq} Hz should stay within ±1.5 dB of 1 kHz (got {diff:.2} dB)"
            );
        }
    }

    #[test]
    fn replay_tv_agc_boosts_quiet_signal_and_limits_loud_pass() {
        let sr = 48_000.0;
        let mut dsp = CameraDsp::new(sr);
        dsp.on_cut(AudioCameraProfile::ReplayTv);

        // Signal faible : ~70 dB SPL (0.0316 linéaire), bien au-dessus du noise floor (35 dB).
        let quiet_amp = calibration::spl_to_linear(70.0);
        let mut peak_out = 0.0_f32;
        for i in 0..(sr as usize * 2) {
            let x = quiet_amp * (2.0 * PI * 1_000.0 * i as f32 / sr).sin();
            let mut frame = [x, x, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
            dsp.process_frame(&mut frame, 2);
            if i > sr as usize {
                peak_out = peak_out.max(frame[0].abs());
            }
        }
        let gain_db = calibration::linear_to_db(peak_out / quiet_amp);
        assert!(
            gain_db >= 12.0,
            "ReplayTv AGC should boost quiet signal by >= 12 dB (got {gain_db:.2} dB)"
        );

        // Passage fort : 130 dB SPL (> 30 linéaire), doit rester strictement sous 0.99.
        let loud_amp = calibration::spl_to_linear(130.0);
        let mut loud_peak = 0.0_f32;
        for i in 0..4_096 {
            let x = loud_amp * (2.0 * PI * 1_000.0 * i as f32 / sr).sin();
            let mut frame = [x, -x, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
            dsp.process_frame(&mut frame, 2);
            loud_peak = loud_peak.max(frame[0].abs()).max(frame[1].abs());
        }
        assert!(
            loud_peak < 0.99,
            "ReplayTv loud pass must stay below 0.99 (got {loud_peak})"
        );
    }

    #[test]
    fn dc_offset_after_asymmetric_saturation_is_tiny() {
        let sr = 48_000.0;
        let mut dsp = CameraDsp::new(sr);
        dsp.on_cut(AudioCameraProfile::ReplayTv);
        let total = (sr * 1.5) as usize;
        let skip = (sr * 0.5) as usize;
        let mut sum = 0.0_f64;
        let mut count = 0usize;
        for i in 0..total {
            let x = 2.0 * (2.0 * PI * 440.0 * i as f32 / sr).sin();
            let mut frame = [x, x, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
            dsp.process_frame(&mut frame, 2);
            if i >= skip {
                sum += frame[0] as f64;
                count += 1;
            }
        }
        let dc = (sum / count as f64).abs();
        assert!(dc < 1e-3, "DC offset too high after saturation: {dc}");
    }

    #[test]
    fn sanitizes_nan_inf_and_extreme_impulses() {
        let mut dsp = CameraDsp::new(48_000.0);
        for profile in [
            AudioCameraProfile::Exterior,
            AudioCameraProfile::Cockpit,
            AudioCameraProfile::Onboard,
            AudioCameraProfile::ReplayTv,
        ] {
            dsp.on_cut(profile);
            for mut frame in [
                [f32::NAN; MAX_CHANNELS],
                [f32::INFINITY; MAX_CHANNELS],
                [f32::NEG_INFINITY; MAX_CHANNELS],
                [1.0e6; MAX_CHANNELS],
                [-1.0e6; MAX_CHANNELS],
            ] {
                dsp.process_frame(&mut frame, MAX_CHANNELS);
                assert!(
                    frame.iter().all(|s| s.is_finite() && s.abs() < 0.99),
                    "profile {profile:?} produced invalid sample: {frame:?}"
                );
            }
        }
    }

    #[test]
    fn stable_across_sample_rates_and_profiles() {
        for sr in [44_100.0_f32, 48_000.0, 88_200.0, 96_000.0, 192_000.0] {
            let mut dsp = CameraDsp::new(sr);
            for profile in [
                AudioCameraProfile::Exterior,
                AudioCameraProfile::Cockpit,
                AudioCameraProfile::Onboard,
                AudioCameraProfile::ReplayTv,
            ] {
                dsp.set_profile(profile);
                for i in 0..2_048 {
                    let x = 0.8 * (2.0 * PI * 440.0 * i as f32 / sr).sin();
                    let mut frame = [x, -x, x * 0.5, 0.0, x * 0.3, -x * 0.3, 0.0, 0.0];
                    dsp.process_frame(&mut frame, 8);
                    assert!(
                        frame.iter().all(|s| s.is_finite() && s.abs() < 0.99),
                        "unstable at {sr} Hz on {profile:?}: {frame:?}"
                    );
                }
            }
        }
    }

    #[test]
    fn stereo_width_narrows_replay_tv_only() {
        let sr = 48_000.0;
        let run = |profile| {
            let mut dsp = CameraDsp::new(sr);
            dsp.on_cut(profile);
            let mut max_r_over_l = 0.0_f32;
            for i in 0..2_048 {
                let x = 0.25 * (2.0 * PI * 1_000.0 * i as f32 / sr).sin();
                let mut frame = [x, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
                dsp.process_frame(&mut frame, 2);
                if i > 512 && frame[0].abs() > 0.01 {
                    max_r_over_l = max_r_over_l.max((frame[1] / frame[0]).abs());
                }
            }
            max_r_over_l
        };
        assert!(run(AudioCameraProfile::Exterior) < 1e-4);
        assert!(run(AudioCameraProfile::ReplayTv) > 0.4);
    }

    #[test]
    fn cpu_budget_at_96khz_8ch_under_two_percent_core() {
        let sr = 96_000.0;
        let mut dsp = CameraDsp::new(sr);
        dsp.on_cut(AudioCameraProfile::ReplayTv);
        let frames = 96_000usize; // 1 seconde audio temps réel.
        let mut frame = [0.25_f32, -0.2, 0.1, 0.0, 0.15, -0.15, 0.05, -0.05];
        let start = Instant::now();
        for i in 0..frames {
            frame[0] = 0.25 * ((i as f32) * 0.01).sin();
            dsp.process_frame(&mut frame, 8);
        }
        let elapsed_ms = start.elapsed().as_secs_f64() * 1000.0;
        // En mode debug non optimisé, on tolère plus de marge ; en release < 20 ms (2 %).
        #[cfg(not(debug_assertions))]
        assert!(
            elapsed_ms < 20.0,
            "camera_dsp exceeded 2% CPU budget at 96 kHz / 8ch: {elapsed_ms:.2} ms/s"
        );
        #[cfg(debug_assertions)]
        assert!(
            elapsed_ms < 400.0,
            "camera_dsp unexpectedly slow in debug at 96 kHz / 8ch: {elapsed_ms:.2} ms/s"
        );
    }

    #[test]
    fn loud_sustained_tunnel_signal_avoids_harsh_clipping_while_preserving_mid_level_linearity() {
        let sr = 48_000.0;
        let mid_amp = calibration::spl_to_linear(95.0);
        for profile in [
            AudioCameraProfile::Exterior,
            AudioCameraProfile::Cockpit,
            AudioCameraProfile::Onboard,
        ] {
            let mut dsp = CameraDsp::new(sr);
            dsp.on_cut(profile);
            let total = (sr * 0.5) as usize;
            let skip = (sr * 0.25) as usize;
            for i in 0..total {
                let x = mid_amp * (2.0 * PI * 440.0 * i as f32 / sr).sin();
                let mut frame = [x, x, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
                dsp.process_frame(&mut frame, 2);
                if i >= skip {
                    assert!(
                        !dsp.snapshot().sat_active,
                        "{profile:?} should stay linear (no saturation) at 95 dB SPL"
                    );
                }
            }
        }

        let loud_amp = calibration::spl_to_linear(126.0);
        let mut dsp = CameraDsp::new(sr);
        dsp.on_cut(AudioCameraProfile::Exterior);
        let total = (sr * 0.8) as usize;
        let skip = (sr * 0.3) as usize;
        let mut sat_frames = 0usize;
        let mut counted = 0usize;
        let mut peak = 0.0_f32;
        for i in 0..total {
            let x = loud_amp * (2.0 * PI * 440.0 * i as f32 / sr).sin();
            let mut frame = [x, x, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
            dsp.process_frame(&mut frame, 2);
            if i >= skip {
                counted += 1;
                if dsp.snapshot().sat_active {
                    sat_frames += 1;
                }
                peak = peak.max(frame[0].abs()).max(frame[1].abs());
            }
        }
        let sat_ratio = sat_frames as f32 / counted as f32;
        assert!(
            peak < 0.99,
            "Exterior 126 dB SPL tunnel signal must stay below 0.99 (got {peak})"
        );
        assert!(
            sat_ratio < 0.05,
            "Exterior 126 dB SPL tunnel signal saturated too often: {:.2}%",
            sat_ratio * 100.0
        );
    }
}
