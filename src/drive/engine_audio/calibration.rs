//! Échelle interne Audio HDR en dB SPL et table des cibles physiques à 1 m.
//!
//! Convention : une amplitude linéaire de `1.0` dans le bus HDR interne correspond
//! à [`REF_SPL_DB`] (`100 dB SPL`). Aucune allocation mémoire n'est effectuée ici.

#![allow(dead_code)]

/// Niveau SPL de référence correspondant à une amplitude linéaire de `1.0`.
pub(super) const REF_SPL_DB: f32 = 100.0;

/// Plancher en dB en dessous duquel [`db_to_linear`] renvoie exactement `0.0`.
const SILENCE_FLOOR_DB: f32 = -120.0;

/// Garde minimale avant `log10` dans [`linear_to_db`].
const MIN_LINEAR_GUARD: f32 = 1e-12;

/// Niveau RMS nominal de référence pour la normalisation des boucles WAV (`-14 dBFS`).
pub(super) const DEFAULT_NOMINAL_RMS: f32 = 0.20;

// ---------------------------------------------------------------------------
// Table centralisée des cibles SPL à 1 m (consommée par AUD-02+)
// ---------------------------------------------------------------------------

/// Moteur avant pleine charge à 1 m (~105 dB SPL).
pub(super) const ENGINE_FRONT_SPL_DB: f32 = 105.0;

/// Échappement arrière pleine charge à 1 m (~115 dB SPL).
pub(super) const EXHAUST_REAR_SPL_DB: f32 = 115.0;

/// Gain maximal supplémentaire lorsque l'échappement est endommagé (+5,5 dB).
pub(super) const EXHAUST_DAMAGE_MAX_BOOST_DB: f32 = 5.5;

/// Sifflement de transmission (~97 dB SPL à 1 m).
pub(super) const TRANSMISSION_WHINE_SPL_DB: f32 = 97.0;

/// Charge / sifflement du turbo (~95 dB SPL à 1 m).
pub(super) const TURBO_SPOOL_SPL_DB: f32 = 95.0;

/// Décharge / flutter turbo (dump valve, stututu) en RMS actif (~104 dB SPL à 1 m).
pub(super) const TURBO_CHATTER_SPL_DB: f32 = 104.0;

/// Crête de détonation au lever de pied (~128 dB SPL à 1 m).
pub(super) const BACKFIRE_OVERRUN_PEAK_SPL_DB: f32 = 128.0;

/// Crête de détonation au passage de rapport (~131 dB SPL à 1 m).
pub(super) const SHIFT_POP_PEAK_SPL_DB: f32 = 131.0;

/// Plage de crête de détonation au passage de rapport sur la 206 WRC (~121 à 141 dB SPL à 1 m).
pub(super) const PEUGEOT_206_SHIFT_POP_MIN_SPL_DB: f32 = 121.0;
pub(super) const PEUGEOT_206_SHIFT_POP_MAX_SPL_DB: f32 = 141.0;

/// Crête de détonation au lever de pied sur la 206 WRC (~121 dB SPL à 1 m, -7 dB / 0.447x).
pub(super) const PEUGEOT_206_OVERRUN_PEAK_SPL_DB: f32 = 121.0;

/// Crête de détonation au lever de pied sur la Subaru Impreza WRC 2000 (~128.5 dB SPL à 1 m).
pub(super) const SUBARU_IMPREZA_OVERRUN_PEAK_SPL_DB: f32 = 128.5;

/// Plage de crête de détonation au passage de rapport sur la Subaru Impreza WRC 2000 (~117 à 125.5 dB SPL à 1 m).
pub(super) const SUBARU_IMPREZA_SHIFT_POP_MIN_SPL_DB: f32 = 117.0;
pub(super) const SUBARU_IMPREZA_SHIFT_POP_MAX_SPL_DB: f32 = 125.5;

/// Crête de détonation au lever de pied sur la Mitsubishi Lancer Evo VI (~138 dB SPL à 1 m).
pub(super) const LANCER_EVO_OVERRUN_PEAK_SPL_DB: f32 = 138.0;

/// Plage de crête de détonation au passage de rapport sur la Mitsubishi Lancer Evo VI (~134 à 143 dB SPL à 1 m).
pub(super) const LANCER_EVO_SHIFT_POP_MIN_SPL_DB: f32 = 134.0;
pub(super) const LANCER_EVO_SHIFT_POP_MAX_SPL_DB: f32 = 143.0;

/// Crête de détonation au lever de pied sur la Ford Sierra RS Cosworth (~130 dB SPL à 1 m).
pub(super) const SIERRA_COSWORTH_OVERRUN_PEAK_SPL_DB: f32 = 130.0;

/// Plage de crête de détonation au passage de rapport sur la Ford Sierra RS Cosworth (~124 à 136 dB SPL à 1 m).
pub(super) const SIERRA_COSWORTH_SHIFT_POP_MIN_SPL_DB: f32 = 124.0;
pub(super) const SIERRA_COSWORTH_SHIFT_POP_MAX_SPL_DB: f32 = 136.0;

/// Crête de détonation au lever de pied sur la Ford Focus WRC 2000 (~133 dB SPL à 1 m).
pub(super) const FOCUS_WRC_OVERRUN_PEAK_SPL_DB: f32 = 133.0;

/// Plage de crête de détonation au passage de rapport sur la Ford Focus WRC 2000 (~126 à 138 dB SPL à 1 m).
pub(super) const FOCUS_WRC_SHIFT_POP_MIN_SPL_DB: f32 = 126.0;
pub(super) const FOCUS_WRC_SHIFT_POP_MAX_SPL_DB: f32 = 138.0;

/// Crête de détonation au départ lancé (~133 dB SPL à 1 m).
pub(super) const LAUNCH_POP_PEAK_SPL_DB: f32 = 133.0;

/// Crête de claquement de rupteur (~124 dB SPL à 1 m).
pub(super) const LIMITER_CRACK_PEAK_SPL_DB: f32 = 124.0;

/// Niveau de roulement de base par roue sur surfaces meubles / roche (~84 dB SPL à 1 m).
pub(super) const TIRE_ROLLING_BASE_SPL_DB: f32 = 84.0;

/// Niveau maximal par roue selon surface (~102 dB SPL à 1 m).
pub(super) const TIRE_SURFACE_MAX_SPL_DB: f32 = 102.0;

/// Niveau maximal par roue en crissement sur asphalte / route dure (~110 dB SPL à 1 m).
pub(super) const TIRE_ASPHALT_MAX_SPL_DB: f32 = 110.0;

/// Crépitement gravier / boue sous caisse (~92 dB SPL max à 1 m).
pub(super) const UNDERBODY_GRAVEL_MAX_SPL_DB: f32 = 92.0;

/// Crête maximale d'impact décor (~128 dB SPL à 1 m).
pub(super) const IMPACT_DECOR_MAX_SPL_DB: f32 = 128.0;

/// Crête maximale d'impact réception (~124 dB SPL à 1 m).
pub(super) const IMPACT_LANDING_MAX_SPL_DB: f32 = 124.0;

/// Crête maximale de frottement carrosserie (~116 dB SPL à 1 m).
pub(super) const IMPACT_SCRAPE_MAX_SPL_DB: f32 = 116.0;

/// Crête maximale d'impact panneau léger (~114 dB SPL à 1 m).
pub(super) const IMPACT_SIGN_MAX_SPL_DB: f32 = 114.0;

/// Crête maximale d'impact doux/amorti (paille, pneus, bois, ~118 dB SPL à 1 m).
pub(super) const IMPACT_SOFT_MAX_SPL_DB: f32 = 118.0;

/// Facteur d'échelle linéaire pour qu'une boucle normalisée à
/// [`DEFAULT_NOMINAL_RMS`] émette exactement `target_spl_db` (RMS) à 1 m.
#[inline]
pub(super) fn nominal_spl_scale(target_spl_db: f32) -> f32 {
    spl_to_linear(target_spl_db) / DEFAULT_NOMINAL_RMS
}

/// Convertit un gain en décibels vers une amplitude linéaire.
///
/// Renvoie `0.0` pour toute valeur non finie ou `<= -120 dB`.
#[inline]
pub(super) fn db_to_linear(db: f32) -> f32 {
    if !db.is_finite() || db <= SILENCE_FLOOR_DB {
        return 0.0;
    }
    10.0_f32.powf(db * 0.05)
}

/// Convertit une amplitude linéaire vers des décibels avec garde anti-`log(0)`.
#[inline]
pub(super) fn linear_to_db(linear: f32) -> f32 {
    if !linear.is_finite() {
        return SILENCE_FLOOR_DB * 2.0;
    }
    20.0 * linear.abs().max(MIN_LINEAR_GUARD).log10()
}

/// Convertit un niveau en dB SPL vers une amplitude linéaire dans le bus HDR interne.
#[inline]
pub(super) fn spl_to_linear(spl_db: f32) -> f32 {
    db_to_linear(spl_db - REF_SPL_DB)
}

/// Convertit une amplitude linéaire du bus HDR interne vers un niveau en dB SPL.
#[inline]
pub(super) fn linear_to_spl(linear: f32) -> f32 {
    REF_SPL_DB + linear_to_db(linear.abs())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn spl_reference_anchors_match_hdr_scale() {
        assert!((spl_to_linear(90.0) - 0.316_227_76).abs() < 1e-4);
        assert!((spl_to_linear(100.0) - 1.0).abs() < 1e-6);
        assert!((spl_to_linear(115.0) - 5.623_413).abs() < 1e-4);
        assert!((spl_to_linear(130.0) - 31.622_776).abs() < 1e-3);
    }

    #[test]
    fn spl_round_trip_is_accurate() {
        for spl in [40.0_f32, 60.0, 85.5, 90.0, 100.0, 115.0, 128.0, 133.0] {
            let linear = spl_to_linear(spl);
            let recovered = linear_to_spl(linear);
            assert!(
                (recovered - spl).abs() < 1e-4,
                "round-trip mismatch for {spl} dB SPL: got {recovered}"
            );
        }
    }

    #[test]
    fn silence_floor_and_non_finite_are_safe() {
        assert_eq!(db_to_linear(-120.0), 0.0);
        assert_eq!(db_to_linear(-200.0), 0.0);
        assert_eq!(db_to_linear(f32::NAN), 0.0);
        assert_eq!(db_to_linear(f32::INFINITY), 0.0);
        assert_eq!(db_to_linear(f32::NEG_INFINITY), 0.0);
        assert!(linear_to_db(0.0).is_finite());
        assert!(linear_to_db(f32::NAN).is_finite());
        assert!(linear_to_db(f32::INFINITY).is_finite());
        assert!(linear_to_spl(0.0).is_finite());
        assert!(linear_to_spl(-1.0).is_finite());
    }
}
