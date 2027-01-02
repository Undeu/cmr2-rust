use serde::Deserialize;

use crate::Result;
use crate::drive::exhaust::OverrunStyle;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub(in crate::drive::engine_audio) enum BankMode {
    #[default]
    Legacy,
    #[serde(rename = "rpm_3layer")]
    Rpm3Layer,
    #[serde(rename = "rpm_layers")]
    RpmLayers,
    #[serde(rename = "multitrack")]
    Multitrack,
}

fn default_one() -> f32 {
    1.0
}

fn default_turbo_gain() -> f32 {
    0.25
}

fn default_turbo_min_pitch() -> f32 {
    0.72
}

fn default_turbo_max_pitch() -> f32 {
    1.38
}

fn default_fade_in_shape() -> f32 {
    -0.255
}

fn default_fade_out_shape() -> f32 {
    0.255
}

fn default_oneshot_threshold() -> f32 {
    0.30
}

fn default_oneshot_rearm() -> f32 {
    0.15
}

fn default_oneshot_cooldown() -> f32 {
    0.35
}

#[derive(Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct CurvePoint {
    pub(super) x: f32,
    pub(super) y: f32,
    #[serde(default)]
    pub(super) shape: f32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub(super) enum EmitterBus {
    Engine,
    Exhaust,
}

#[derive(Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct MultitrackClipSpec {
    pub(super) file: String,
    pub(super) start_rpm: f32,
    pub(super) end_rpm: f32,
    pub(super) ref_rpm: f32,
    #[serde(default)]
    pub(super) gain_db: f32,
    #[serde(default)]
    pub(super) fade_in: Option<[f32; 2]>,
    #[serde(default = "default_fade_in_shape")]
    pub(super) fade_in_shape: f32,
    #[serde(default)]
    pub(super) fade_out: Option<[f32; 2]>,
    #[serde(default = "default_fade_out_shape")]
    pub(super) fade_out_shape: f32,
}

#[derive(Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct ThrottleOneshotSpec {
    pub(super) file: String,
    #[serde(default = "default_oneshot_threshold")]
    pub(super) threshold: f32,
    #[serde(default = "default_oneshot_rearm")]
    pub(super) rearm: f32,
    #[serde(default)]
    pub(super) gain_db: f32,
    #[serde(default = "default_oneshot_cooldown")]
    pub(super) cooldown_s: f32,
}

#[derive(Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct MultitrackTrackSpec {
    pub(super) bus: EmitterBus,
    #[serde(default)]
    pub(super) gain_db: f32,
    #[serde(default)]
    pub(super) rpm_db: Vec<CurvePoint>,
    #[serde(default)]
    pub(super) throttle_db: Vec<CurvePoint>,
    #[serde(default)]
    pub(super) cone_db: Vec<CurvePoint>,
    #[serde(default)]
    pub(super) distance_db: Vec<CurvePoint>,
    #[serde(default)]
    pub(super) clips: Vec<MultitrackClipSpec>,
    #[serde(default)]
    pub(super) oneshots: Vec<ThrottleOneshotSpec>,
}

#[derive(Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct MultitrackMixSpec {
    #[serde(default)]
    pub(super) master_db: f32,
    pub(super) tracks: Vec<MultitrackTrackSpec>,
}

#[derive(Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct RpmLayerSpec {
    pub(super) rpm: f32,
    pub(super) front: String,
    pub(super) rear: String,
    #[serde(default = "default_one")]
    pub(super) gain: f32,
}

#[derive(Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct TurboSpoolSpec {
    pub(super) file: String,
    #[serde(default = "default_turbo_gain")]
    pub(super) gain: f32,
    #[serde(default = "default_turbo_min_pitch")]
    pub(super) min_pitch: f32,
    #[serde(default = "default_turbo_max_pitch")]
    pub(super) max_pitch: f32,
    #[serde(default)]
    pub(super) gain_db: Option<f32>,
    #[serde(default)]
    pub(super) volume_db_curve: Vec<CurvePoint>,
    #[serde(default)]
    pub(super) pitch_octaves_curve: Vec<CurvePoint>,
}

#[derive(Clone, Copy, Debug, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct BackfireConfig {
    #[serde(default)]
    pub(super) overrun_style: Option<OverrunStyle>,
    #[serde(default)]
    pub(super) overrun_peak_spl_db: Option<f32>,
    #[serde(default)]
    pub(super) shift_min_spl_db: Option<f32>,
    #[serde(default)]
    pub(super) shift_max_spl_db: Option<f32>,
    #[serde(default)]
    pub(super) shift_pitch_jitter: Option<bool>,
    #[serde(default)]
    pub(super) overrun_flame_scale: Option<f32>,
}

#[derive(Clone, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub(in crate::drive::engine_audio) struct BankConfig {
    #[serde(default)]
    pub(in crate::drive::engine_audio) mode: BankMode,
    #[serde(default)]
    pub(super) prelooped: bool,
    #[serde(default)]
    pub(super) idle_rpm: Option<f32>,
    #[serde(default)]
    pub(super) slow_rpm: Option<f32>,
    #[serde(default)]
    pub(super) mid_rpm: Option<f32>,
    #[serde(default)]
    pub(super) top_rpm: Option<f32>,
    #[serde(default)]
    pub(super) installed_whine: Option<String>,
    #[serde(default)]
    pub(in crate::drive::engine_audio) stem: Option<String>,
    #[serde(default)]
    pub(super) on_layers: Vec<RpmLayerSpec>,
    #[serde(default)]
    pub(super) off_layers: Vec<RpmLayerSpec>,
    #[serde(default)]
    pub(super) interior_mix: Option<MultitrackMixSpec>,
    #[serde(default)]
    pub(super) exterior_mix: Option<MultitrackMixSpec>,
    #[serde(default)]
    pub(super) turbo_spool: Option<TurboSpoolSpec>,
    #[serde(default)]
    pub(super) load_exponent: Option<f32>,
    #[serde(default)]
    pub(super) overdrive: Option<f32>,
    #[serde(default)]
    pub(super) front_gain: Option<f32>,
    #[serde(default)]
    pub(super) rear_gain: Option<f32>,
    #[serde(default)]
    pub(super) exhaust_gain: Option<f32>,
    #[serde(default)]
    pub(super) spl_trim_db: Option<f32>,
    #[serde(default)]
    pub(super) backfire: Option<BackfireConfig>,
}

fn validate_curve(label: &str, curve: &[CurvePoint]) -> Result<()> {
    for pt in curve {
        if !pt.x.is_finite() || !pt.y.is_finite() || !pt.shape.is_finite() {
            return Err(format!("{label}: point de courbe non fini").into());
        }
    }
    Ok(())
}

fn validate_turbo_spool(turbo: &TurboSpoolSpec) -> Result<()> {
    if turbo.file.is_empty()
        || !turbo.gain.is_finite()
        || turbo.gain < 0.0
        || !turbo.min_pitch.is_finite()
        || turbo.min_pitch <= 0.0
        || !turbo.max_pitch.is_finite()
        || turbo.max_pitch < turbo.min_pitch
        || turbo.gain_db.is_some_and(|v| !v.is_finite())
    {
        return Err("turbo_spool invalide dans bank.json".into());
    }
    validate_curve("turbo_spool.volume_db_curve", &turbo.volume_db_curve)?;
    validate_curve("turbo_spool.pitch_octaves_curve", &turbo.pitch_octaves_curve)?;
    Ok(())
}

fn validate_multitrack_mix(label: &str, mix: &MultitrackMixSpec) -> Result<()> {
    if !mix.master_db.is_finite() {
        return Err(format!("{label}: master_db invalide").into());
    }
    if mix.tracks.is_empty() {
        return Err(format!("{label}: au moins une piste requise").into());
    }
    for (ti, track) in mix.tracks.iter().enumerate() {
        if !track.gain_db.is_finite() {
            return Err(format!("{label}.tracks[{ti}]: gain_db invalide").into());
        }
        validate_curve(&format!("{label}.tracks[{ti}].rpm_db"), &track.rpm_db)?;
        validate_curve(
            &format!("{label}.tracks[{ti}].throttle_db"),
            &track.throttle_db,
        )?;
        validate_curve(&format!("{label}.tracks[{ti}].cone_db"), &track.cone_db)?;
        validate_curve(
            &format!("{label}.tracks[{ti}].distance_db"),
            &track.distance_db,
        )?;
        for (ci, clip) in track.clips.iter().enumerate() {
            if clip.file.is_empty()
                || !clip.start_rpm.is_finite()
                || !clip.end_rpm.is_finite()
                || clip.end_rpm <= clip.start_rpm
                || !clip.ref_rpm.is_finite()
                || clip.ref_rpm < 0.0
                || !clip.gain_db.is_finite()
                || !clip.fade_in_shape.is_finite()
                || !clip.fade_out_shape.is_finite()
            {
                return Err(format!("{label}.tracks[{ti}].clips[{ci}] invalide").into());
            }
            if let Some([a, b]) = clip.fade_in
                && (!a.is_finite() || !b.is_finite() || b <= a)
            {
                return Err(format!("{label}.tracks[{ti}].clips[{ci}].fade_in invalide").into());
            }
            if let Some([a, b]) = clip.fade_out
                && (!a.is_finite() || !b.is_finite() || b <= a)
            {
                return Err(format!("{label}.tracks[{ti}].clips[{ci}].fade_out invalide").into());
            }
        }
        for (oi, os) in track.oneshots.iter().enumerate() {
            if os.file.is_empty()
                || !os.threshold.is_finite()
                || !os.rearm.is_finite()
                || os.threshold <= os.rearm
                || !os.gain_db.is_finite()
                || !os.cooldown_s.is_finite()
                || os.cooldown_s < 0.0
            {
                return Err(format!("{label}.tracks[{ti}].oneshots[{oi}] invalide").into());
            }
        }
    }
    Ok(())
}

impl BankConfig {
    pub(super) fn validate(&self) -> Result<()> {
        for (label, value) in [
            ("installed_whine", self.installed_whine.as_deref()),
            ("stem", self.stem.as_deref()),
        ] {
            if let Some(stem) = value
                && (stem.is_empty()
                    || !stem.bytes().all(|byte| {
                        byte.is_ascii_lowercase() || byte.is_ascii_digit() || b"-_".contains(&byte)
                    }))
            {
                return Err(format!("{label} invalide dans bank.json").into());
            }
        }
        if let Some(trim) = self.spl_trim_db
            && (!trim.is_finite() || !(-24.0..=24.0).contains(&trim))
        {
            return Err("spl_trim_db invalide dans bank.json".into());
        }
        if let Some(bf) = self.backfire {
            if let Some(v) = bf.overrun_peak_spl_db
                && (!v.is_finite() || !(80.0..=145.0).contains(&v))
            {
                return Err("backfire.overrun_peak_spl_db invalide dans bank.json".into());
            }
            if let Some(v) = bf.shift_min_spl_db
                && (!v.is_finite() || !(80.0..=150.0).contains(&v))
            {
                return Err("backfire.shift_min_spl_db invalide dans bank.json".into());
            }
            if let Some(v) = bf.shift_max_spl_db
                && (!v.is_finite() || !(80.0..=150.0).contains(&v))
            {
                return Err("backfire.shift_max_spl_db invalide dans bank.json".into());
            }
            if let (Some(lo), Some(hi)) = (bf.shift_min_spl_db, bf.shift_max_spl_db)
                && lo > hi
            {
                return Err("backfire.shift_min_spl_db > shift_max_spl_db dans bank.json".into());
            }
            if let Some(v) = bf.overrun_flame_scale
                && (!v.is_finite() || !(0.0..=2.0).contains(&v))
            {
                return Err("backfire.overrun_flame_scale invalide dans bank.json".into());
            }
        }
        if let Some(idle) = self.idle_rpm
            && (!idle.is_finite() || idle <= 0.0)
        {
            return Err("idle_rpm invalide dans bank.json".into());
        }
        if self.mode == BankMode::Rpm3Layer {
            let (Some(slow), Some(mid), Some(top)) = (self.slow_rpm, self.mid_rpm, self.top_rpm)
            else {
                return Err(
                    "bank.json en mode rpm_3layer requiert slow_rpm, mid_rpm et top_rpm".into(),
                );
            };
            if ![slow, mid, top].into_iter().all(|v| v.is_finite() && v > 0.0)
                || !(slow < mid && mid < top)
            {
                return Err("bank.json requiert 0 < slow_rpm < mid_rpm < top_rpm".into());
            }
        }
        if self.mode == BankMode::RpmLayers {
            if self.on_layers.len() < 2 {
                return Err("bank.json en mode rpm_layers requiert au moins 2 on_layers".into());
            }
            let validate_stack = |label: &str, stack: &[RpmLayerSpec]| -> Result<()> {
                let mut prev = 0.0_f32;
                for layer in stack {
                    if !layer.rpm.is_finite() || layer.rpm <= prev {
                        return Err(
                            format!("{label}: rpm doivent être finis et strictement croissants")
                                .into(),
                        );
                    }
                    if !layer.gain.is_finite() || layer.gain < 0.0 {
                        return Err(format!("{label}: gain invalide").into());
                    }
                    if layer.front.is_empty() || layer.rear.is_empty() {
                        return Err(format!("{label}: nom de fichier manquant").into());
                    }
                    prev = layer.rpm;
                }
                Ok(())
            };
            validate_stack("on_layers", &self.on_layers)?;
            if !self.off_layers.is_empty() {
                validate_stack("off_layers", &self.off_layers)?;
            }
            if let Some(turbo) = &self.turbo_spool {
                validate_turbo_spool(turbo)?;
            }
            if let Some(exp) = self.load_exponent
                && (!exp.is_finite() || exp <= 0.0)
            {
                return Err("load_exponent invalide dans bank.json".into());
            }
            if let Some(od) = self.overdrive
                && (!od.is_finite() || od < 0.0)
            {
                return Err("overdrive invalide dans bank.json".into());
            }
            for (label, g) in [
                ("front_gain", self.front_gain),
                ("rear_gain", self.rear_gain),
            ] {
                if let Some(val) = g
                    && (!val.is_finite() || val < 0.0)
                {
                    return Err(format!("{label} invalide dans bank.json").into());
                }
            }
        }
        if self.mode == BankMode::Multitrack {
            if self.exterior_mix.is_none() && self.interior_mix.is_none() {
                return Err(
                    "bank.json en mode multitrack requiert interior_mix ou exterior_mix".into(),
                );
            }
            if let Some(mix) = &self.interior_mix {
                validate_multitrack_mix("interior_mix", mix)?;
            }
            if let Some(mix) = &self.exterior_mix {
                validate_multitrack_mix("exterior_mix", mix)?;
            }
            if let Some(turbo) = &self.turbo_spool {
                validate_turbo_spool(turbo)?;
            }
            if let Some(g) = self.exhaust_gain
                && (!g.is_finite() || g < 0.0)
            {
                return Err("exhaust_gain invalide dans bank.json".into());
            }
        }
        Ok(())
    }
}
