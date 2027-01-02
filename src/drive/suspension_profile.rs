use glam::*;
use serde::Deserialize;

pub(super) const DEFAULT_PROFILE: &str = include_str!("../../cars/206/suspension.json");
pub(super) const PROFILE_PATH: &str =
    concat!(env!("CARGO_MANIFEST_DIR"), "/cars/206/suspension.json");
const DEFAULT_TARMAC_206: &str = include_str!("../../cars/206/tarmac_suspension.json");

#[derive(Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct Profile {
    #[serde(rename = "basis", deserialize_with = "description")]
    _basis: (),
    #[serde(rename = "coordinates", deserialize_with = "description")]
    _coordinates: (),
    pub front: AxleData,
    pub rear: AxleData,
    pub damper: DamperData,
    pub steering: SteeringData,
}

#[derive(Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct AxleData {
    pub bump_mm: f32,
    pub droop_mm: f32,
    pub spring_n_per_mm: f32,
    pub compression_n_s_per_m: f32,
    pub rebound_n_s_per_m: f32,
    pub camber_deg: f32,
    pub toe_in_deg: f32,
    pub ball_mm: [f32; 3],
    pub top_mount_mm: [f32; 3],
    pub arm_pivots_mm: [[f32; 3]; 2],
    pub link_upright_mm: Option<[f32; 3]>,
    pub link_inboard_mm: Option<[f32; 3]>,
    pub rack_half_stroke_mm: f32,
    pub anti_roll: Option<BarData>,
    pub upper_arm: Option<UpperArmData>,
    pub inverted_arm: Option<InvertedArmData>,
    pub trailing_arm: Option<TrailingArmData>,
    pub rubber_cone: Option<RubberConeData>,
}

#[derive(Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct UpperArmData {
    pub ball_mm: [f32; 3],
    pub pivots_mm: [[f32; 3]; 2],
    pub damper_arm_mm: [f32; 3],
    #[serde(default)]
    pub damper_on_upper_arm: bool,
}

#[derive(Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct TrailingArmData {
    pub damper_arm_mm: [f32; 3],
    #[serde(default)]
    pub live_axle_rc_y_mm: Option<f32>,
}

#[derive(Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct RubberConeData {
    pub chassis_mm: [f32; 3],
    pub arm_mm: [f32; 3],
    pub progression_per_mm: f32,
}

#[derive(Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct InvertedArmData {
    pub damper_upright_mm: [f32; 3],
}

#[derive(Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct BarData {
    pub outer_diameter_mm: f32,
    pub inner_diameter_mm: f32,
    pub shear_modulus_gpa: f32,
    pub stiffness_scale: Option<f32>,
    pub bearing_mm: [f32; 3],
    pub lever_axis_mm: [f32; 3],
    pub lever_tip_mm: [f32; 3],
    pub drop_link_arm_mm: [f32; 3],
}

#[derive(Clone, Copy, Deserialize, serde::Serialize)]
#[serde(deny_unknown_fields)]
pub(super) struct DamperData {
    pub compression_knee_mps: f32,
    pub rebound_knee_mps: f32,
    pub hydraulic_window_mm: f32,
    pub hydraulic_n_s_per_m: f32,
    pub hydraulic_knee_mps: f32,
    pub bump_rubber_window_mm: f32,
    pub bump_rubber_n_per_mm2: f32,
    pub top_out_window_mm: f32,
    pub top_out_n_per_mm2: f32,
}

#[derive(Clone, Copy, Deserialize, serde::Serialize)]
#[serde(deny_unknown_fields)]
pub(super) struct TarmacAxle {
    // Limits in the linkage coordinate, measured from the shared neutral hub.
    pub bump_mm: f32,
    pub droop_mm: f32,
    pub spring_n_per_mm: f32,
    pub compression_n_s_per_m: f32,
    pub rebound_n_s_per_m: f32,
    pub bar_diameter_mm: f32,
    // Alignment adjustments at the hub, relative to the common geometry.
    #[serde(default)]
    pub camber_offset_deg: f32,
    #[serde(default)]
    pub toe_in_offset_deg: f32,
    pub damper: DamperData,
}

// Estimated 206 asphalt kit, front then rear. The mechanical parts share
// the hardpoints of cars/206/suspension.json. Rates are specified at the damper.
pub(super) fn tarmac_206() -> [TarmacAxle; 2] {
    static TARMAC: std::sync::OnceLock<[TarmacAxle; 2]> = std::sync::OnceLock::new();
    *TARMAC.get_or_init(|| {
        serde_json::from_str(DEFAULT_TARMAC_206)
            .expect("invalid built-in 206 tarmac suspension")
    })
}

pub(super) fn point(mm: [f32; 3]) -> Vec3 {
    Vec3::from_array(mm) * 0.001
}

fn description<'de, D: serde::Deserializer<'de>>(input: D) -> Result<(), D::Error> {
    String::deserialize(input).map(|_| ())
}

#[derive(Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct SteeringData {
    pub response_per_s: f32,
    pub linear_input_share: f32,
}

impl Profile {
    pub fn validate(self) -> Result<(), String> {
        let d = self.damper;
        if !(positive(self.steering.response_per_s)
            && (0.0..=1.0).contains(&self.steering.linear_input_share))
        {
            return Err("caractéristiques de direction invalides".into());
        }
        if ![
            d.compression_knee_mps,
            d.rebound_knee_mps,
            d.hydraulic_window_mm,
            d.hydraulic_n_s_per_m,
            d.hydraulic_knee_mps,
            d.bump_rubber_window_mm,
            d.bump_rubber_n_per_mm2,
            d.top_out_window_mm,
            d.top_out_n_per_mm2,
        ]
        .into_iter()
        .all(positive)
        {
            return Err("caractéristiques d’amortisseur invalides".into());
        }
        for (axle, a) in [("avant", self.front), ("arrière", self.rear)] {
            let rates = [
                a.bump_mm,
                a.droop_mm,
                a.spring_n_per_mm,
                a.compression_n_s_per_m,
                a.rebound_n_s_per_m,
            ];
            let points = [
                a.ball_mm,
                a.top_mount_mm,
                a.arm_pivots_mm[0],
                a.arm_pivots_mm[1],
            ];
            let upper_valid = a.upper_arm.is_none_or(|upper| {
                [
                    upper.ball_mm,
                    upper.pivots_mm[0],
                    upper.pivots_mm[1],
                    upper.damper_arm_mm,
                ]
                .into_iter()
                .flatten()
                .all(f32::is_finite)
            });
            // The two axle types reuse the reference points for their equivalent
            // distance constraints. The inverted triangle has one chassis pivot.
            let inverted_valid = a.inverted_arm.is_none_or(|rear| {
                rear.damper_upright_mm.into_iter().all(f32::is_finite)
                    && a.link_inboard_mm == Some(a.arm_pivots_mm[0])
            });
            let bar_valid = a.anti_roll.is_none_or(|b| {
                positive(b.outer_diameter_mm)
                    && positive(b.shear_modulus_gpa)
                    && b.stiffness_scale.is_none_or(positive)
                    && b.inner_diameter_mm >= 0.0
                    && b.inner_diameter_mm < b.outer_diameter_mm
                    && [
                        b.bearing_mm,
                        b.lever_axis_mm,
                        b.lever_tip_mm,
                        b.drop_link_arm_mm,
                    ]
                    .into_iter()
                    .flatten()
                    .all(f32::is_finite)
                    && b.lever_axis_mm[0] == b.lever_tip_mm[0]
                    && b.lever_axis_mm[1..] == b.bearing_mm[1..]
            });
            let links_valid = match (a.trailing_arm, a.link_inboard_mm, a.link_upright_mm) {
                (Some(arm), None, None) => {
                    arm.damper_arm_mm.into_iter().all(f32::is_finite)
                        && arm
                            .live_axle_rc_y_mm
                            .is_none_or(|y| y.is_finite() && (-350.0..=200.0).contains(&y))
                }
                (None, Some(inner), Some(outer)) => {
                    inner.into_iter().chain(outer).all(f32::is_finite)
                }
                _ => false,
            };
            let cone_valid = a.rubber_cone.is_none_or(|cone| {
                (a.upper_arm.is_some() || a.trailing_arm.is_some())
                    && positive(cone.progression_per_mm)
                    && cone
                        .chassis_mm
                        .into_iter()
                        .chain(cone.arm_mm)
                        .all(f32::is_finite)
            });
            if !(rates.into_iter().all(positive)
                && upper_valid
                && inverted_valid
                && bar_valid
                && links_valid
                && cone_valid
                && points.into_iter().flatten().all(f32::is_finite)
                && a.camber_deg.abs() < 20.0
                && a.toe_in_deg.abs() < 20.0
                && a.rack_half_stroke_mm.is_finite()
                && a.rack_half_stroke_mm >= 0.0
                && d.hydraulic_window_mm < a.bump_mm
                && d.bump_rubber_window_mm < a.bump_mm
                && d.top_out_window_mm < a.droop_mm)
            {
                return Err(format!(
                    "cotes ou caractéristiques invalides sur le train {axle}"
                ));
            }
        }
        if self.front.inverted_arm.is_some()
            || self.front.trailing_arm.is_some()
            || (self.rear.upper_arm.is_some()
                && (self.rear.inverted_arm.is_some() || self.rear.trailing_arm.is_some()))
            || (self.rear.trailing_arm.is_some() && self.rear.inverted_arm.is_some())
        {
            return Err("type de guidage incompatible avec cet essieu".into());
        }
        if self.rear.rack_half_stroke_mm != 0.0 {
            return Err("la biellette de pince arrière est fixe".into());
        }
        Ok(())
    }
}

fn positive(value: f32) -> bool {
    value.is_finite() && value > 0.0
}

#[cfg(test)]
mod tests {
    use super::*;

    fn base_profile() -> Profile {
        serde_json::from_str(DEFAULT_PROFILE).expect("valid default 206 profile")
    }

    #[test]
    fn default_profile_and_tarmac_kit_are_valid() {
        assert!(base_profile().validate().is_ok());
        let tarmac = tarmac_206();
        assert_eq!(tarmac.len(), 2);
        assert!(tarmac[0].spring_n_per_mm > 0.0);
        assert!(tarmac[1].spring_n_per_mm > 0.0);
    }

    #[test]
    fn rejects_invalid_steering_and_damper_parameters() {
        let mut p = base_profile();
        p.steering.response_per_s = 0.0;
        assert!(p.validate().is_err());

        let mut p = base_profile();
        p.steering.linear_input_share = 1.2;
        assert!(p.validate().is_err());

        let mut p = base_profile();
        p.steering.linear_input_share = -0.1;
        assert!(p.validate().is_err());

        let mut p = base_profile();
        p.damper.compression_knee_mps = f32::NAN;
        assert!(p.validate().is_err());

        let mut p = base_profile();
        p.damper.hydraulic_n_s_per_m = -10.0;
        assert!(p.validate().is_err());
    }

    #[test]
    fn rejects_invalid_axle_rates_angles_and_damper_windows() {
        let mut p = base_profile();
        p.front.spring_n_per_mm = 0.0;
        assert!(p.validate().is_err());

        let mut p = base_profile();
        p.rear.camber_deg = 25.0;
        assert!(p.validate().is_err());

        let mut p = base_profile();
        p.front.toe_in_deg = -21.0;
        assert!(p.validate().is_err());

        let mut p = base_profile();
        p.damper.hydraulic_window_mm = p.front.bump_mm;
        assert!(p.validate().is_err());

        let mut p = base_profile();
        p.damper.bump_rubber_window_mm = p.front.bump_mm + 1.0;
        assert!(p.validate().is_err());

        let mut p = base_profile();
        p.damper.top_out_window_mm = p.rear.droop_mm;
        assert!(p.validate().is_err());
    }

    #[test]
    fn rejects_invalid_anti_roll_bar_geometry_and_material() {
        let mut p = base_profile();
        p.front.anti_roll.as_mut().unwrap().inner_diameter_mm = 15.0;
        assert!(p.validate().is_err());

        let mut p = base_profile();
        p.front.anti_roll.as_mut().unwrap().shear_modulus_gpa = 0.0;
        assert!(p.validate().is_err());

        let mut p = base_profile();
        p.front.anti_roll.as_mut().unwrap().lever_tip_mm[0] += 5.0;
        assert!(p.validate().is_err());

        let mut p = base_profile();
        p.front.anti_roll.as_mut().unwrap().lever_axis_mm[1] += 2.0;
        assert!(p.validate().is_err());
    }

    #[test]
    fn rejects_incompatible_guidance_links_and_rubber_cone() {
        let mut p = base_profile();
        p.rear.rack_half_stroke_mm = 10.0;
        assert!(p.validate().is_err());

        let mut p = base_profile();
        p.front.inverted_arm = Some(InvertedArmData {
            damper_upright_mm: [-70.0, 55.0, -4.0],
        });
        assert!(p.validate().is_err());

        let mut p = base_profile();
        p.rear.upper_arm = Some(UpperArmData {
            ball_mm: [-100.0, 100.0, 0.0],
            pivots_mm: [[-350.0, 100.0, -100.0], [-350.0, 100.0, 100.0]],
            damper_arm_mm: [-150.0, -50.0, 0.0],
            damper_on_upper_arm: false,
        });
        p.rear.inverted_arm = Some(InvertedArmData {
            damper_upright_mm: [-70.0, 55.0, -4.0],
        });
        assert!(p.validate().is_err());

        let mut p = base_profile();
        p.front.rubber_cone = Some(RubberConeData {
            chassis_mm: [-200.0, 100.0, 0.0],
            arm_mm: [-200.0, 0.0, 0.0],
            progression_per_mm: 0.02,
        });
        assert!(p.validate().is_err());

        let mut p = base_profile();
        p.front.link_inboard_mm = None;
        assert!(p.validate().is_err());

        let mut p = base_profile();
        p.rear.trailing_arm = Some(TrailingArmData {
            damper_arm_mm: [-100.0, 0.0, -50.0],
            live_axle_rc_y_mm: None,
        });
        // Still has link_inboard_mm/link_upright_mm -> invalid combination
        assert!(p.validate().is_err());
    }
}
