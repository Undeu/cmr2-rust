use glam::*;

use super::Tires;

// Assetto Corsa 1.16.4, ks_audi_sport_quattro_rally/data.acd, tyres.ini v10.
// The two axles use the same compound coefficients. ANGULAR_INERTIA includes the brake disc.
pub(super) const RADIUS: f32 = 0.320;
pub(super) const RADIUS_GROWTH: f32 = 0.000_010;
pub(super) const INERTIA: [f32; 2] = [1.50, 1.45];
pub(super) const RATE: f32 = 296_163.0;
pub(super) const DAMPING: f32 = 500.0;
const RATE_REFERENCE_PRESSURE: f32 = 23.0;
pub(super) const IDEAL_PRESSURE: f32 = 29.0;
pub(super) const IDEAL_TEMPERATURE: f32 = 85.0;
pub(super) const PRESSURE_RATE_GAIN: f32 = 9398.0;
pub(super) const RELAXATION_LENGTH: f32 = 0.07478;
pub(super) const REFERENCE_LOAD: f32 = 2843.0;
pub(super) const BRAKING_GAIN: f32 = 1.05;
pub(super) const ROLLING_RESISTANCE: Vec3 = vec3(12.0, 0.000723, 5512.0);

const FRICTION_LIMIT_ANGLE: f32 = 7.91 * 0.017453;
const FLEX_GAIN: f32 = 0.0302;
const COMBINED_STIFFNESS_X: f32 = 1.04;
const SPEED_SENSITIVITY: f32 = 0.003401;
const CAMBER_GAIN: f32 = 0.132;
const DCAMBER: Vec2 = vec2(1.2, -15.0);
const FALLOFF_LEVEL: f32 = 0.89;
const FALLOFF_SPEED: f32 = 2.0;
const DRY_ASPHALT_DRIVE_FALLOFF_LEVEL: f32 = 0.94;
const DRY_ASPHALT_LATERAL_LOAD_EXPONENT: f32 = 0.92;
const DRY_ASPHALT_LATERAL_PEAK_SCALE: f32 = 0.87;
const DRY_ASPHALT_LATERAL_FALLOFF_LEVEL: f32 = 0.965;
const DRY_ASPHALT_EXCESS_LATERAL_SLIDE: f32 = 0.25;
const PRESSURE_FLEX_GAIN: f32 = 0.5;
const MAX_NORMALIZED_SLIP: f32 = 50.0;

#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct CompoundParams {
    pub lateral_load_exponent: f32,
    pub lateral_peak_scale: f32,
    pub lateral_falloff_level: f32,
    pub drive_falloff_level: f32,
    pub brake_falloff_level: f32,
    pub falloff_speed: f32,
    pub braking_gain_scale: f32,
    pub camber_gain_scale: f32,
    pub excess_lateral_slide: f32,
    pub adjust_lateral_scrub_speed: bool,
}

impl CompoundParams {
    pub(super) const BASE: Self = Self {
        lateral_load_exponent: 0.7641,
        lateral_peak_scale: 1.0,
        lateral_falloff_level: FALLOFF_LEVEL,
        drive_falloff_level: FALLOFF_LEVEL,
        brake_falloff_level: FALLOFF_LEVEL,
        falloff_speed: FALLOFF_SPEED,
        braking_gain_scale: 1.0,
        camber_gain_scale: 1.0,
        excess_lateral_slide: 1.0,
        adjust_lateral_scrub_speed: false,
    };

    pub(super) const DRY_ASPHALT: Self = Self {
        lateral_load_exponent: DRY_ASPHALT_LATERAL_LOAD_EXPONENT,
        lateral_peak_scale: DRY_ASPHALT_LATERAL_PEAK_SCALE,
        lateral_falloff_level: DRY_ASPHALT_LATERAL_FALLOFF_LEVEL,
        drive_falloff_level: DRY_ASPHALT_DRIVE_FALLOFF_LEVEL,
        brake_falloff_level: FALLOFF_LEVEL,
        falloff_speed: FALLOFF_SPEED,
        braking_gain_scale: 1.0,
        camber_gain_scale: 1.0,
        excess_lateral_slide: DRY_ASPHALT_EXCESS_LATERAL_SLIDE,
        adjust_lateral_scrub_speed: true,
    };

    pub(super) const fn for_dry_asphalt(dry_asphalt: bool) -> &'static Self {
        if dry_asphalt {
            &Self::DRY_ASPHALT
        } else {
            &Self::BASE
        }
    }

    pub(super) fn lerp(self, other: Self, t: f32) -> Self {
        let f = t.clamp(0.0, 1.0);
        let l = |a: f32, b: f32| a + (b - a) * f;
        // When `excess_lateral_slide == 1.0`, the scrub-speed adjustment is an exact no-op,
        // so enabling it whenever either endpoint uses it yields a C0/C1 smooth blend.
        let a_excess = if self.adjust_lateral_scrub_speed {
            self.excess_lateral_slide
        } else {
            1.0
        };
        let b_excess = if other.adjust_lateral_scrub_speed {
            other.excess_lateral_slide
        } else {
            1.0
        };
        let adjust = self.adjust_lateral_scrub_speed || other.adjust_lateral_scrub_speed;
        Self {
            lateral_load_exponent: l(self.lateral_load_exponent, other.lateral_load_exponent),
            lateral_peak_scale: l(self.lateral_peak_scale, other.lateral_peak_scale),
            lateral_falloff_level: l(self.lateral_falloff_level, other.lateral_falloff_level),
            drive_falloff_level: l(self.drive_falloff_level, other.drive_falloff_level),
            brake_falloff_level: l(self.brake_falloff_level, other.brake_falloff_level),
            falloff_speed: l(self.falloff_speed, other.falloff_speed),
            braking_gain_scale: l(self.braking_gain_scale, other.braking_gain_scale),
            camber_gain_scale: l(self.camber_gain_scale, other.camber_gain_scale),
            excess_lateral_slide: if adjust { l(a_excess, b_excess) } else { 1.0 },
            adjust_lateral_scrub_speed: adjust,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Carcass {
    pub reference_load: f32,
    pub rate_scale: f32,
    pub damping_scale: f32,
}

impl Carcass {
    #[allow(dead_code)]
    pub(super) const DEFAULT: Self = Self {
        reference_load: REFERENCE_LOAD,
        rate_scale: 1.0,
        damping_scale: 1.0,
    };

    pub(super) fn for_tires(tires: Tires, vehicle_reference_load: f32) -> Self {
        // Vertical stiffness and damping factors relative to the 206 WRC dry tarmac tire.
        // Higher-sidewall gravel, mud, and snow tires flex more vertically.
        let spec = super::tire_model::tire_spec(tires);
        let ref_load = vehicle_reference_load.max(500.0);
        let load_scale = (ref_load / REFERENCE_LOAD).clamp(0.45, 1.50);
        Self {
            reference_load: ref_load,
            rate_scale: spec.vertical_rate_scale * load_scale,
            damping_scale: spec.vertical_damping_scale * load_scale,
        }
    }

    pub(super) fn vertical_rate(self, pressure: f32) -> f32 {
        vertical_rate(pressure) * self.rate_scale
    }

    pub(super) fn vertical_damping(self) -> f32 {
        DAMPING * self.damping_scale
    }
}

// Pure force capacity at the reference friction setting, before dynamic losses.
pub(super) fn load_grip(load: f32, dry_asphalt: bool) -> Vec2 {
    load_grip_for(load, REFERENCE_LOAD, dry_asphalt)
}

pub(super) fn load_grip_for(load: f32, reference_load: f32, dry_asphalt: bool) -> Vec2 {
    load_grip_with_params_for(load, reference_load, CompoundParams::for_dry_asphalt(dry_asphalt))
}

pub(super) fn load_grip_with_params(load: f32, params: &CompoundParams) -> Vec2 {
    load_grip_with_params_for(load, REFERENCE_LOAD, params)
}

pub(super) fn load_grip_with_params_for(
    load: f32,
    reference_load: f32,
    params: &CompoundParams,
) -> Vec2 {
    let ref_load = reference_load.max(1.0);
    let ratio = load / ref_load;
    1.44 * ref_load * vec2(ratio.powf(0.7809), ratio.powf(params.lateral_load_exponent))
}

pub(super) fn vertical_rate(pressure: f32) -> f32 {
    (RATE + PRESSURE_RATE_GAIN * (pressure - RATE_REFERENCE_PRESSURE)).max(0.0)
}

#[derive(Clone, Copy)]
pub(super) struct Contact {
    pub load: f32,
    pub reference_load: f32,
    pub speed: f32,
    pub camber: f32,
    pub friction: f32,
    pub pressure_ratio: f32,
    pub patch_length: f32,
    pub lateral_stiffness_scale: f32,
}

#[derive(Default)]
pub(super) struct Forces {
    pub force: Vec2,
    pub aligning_moment: f32,
    pub normalized_slip: f32,
}

impl Contact {
    fn effective_reference_load(&self) -> f32 {
        if self.reference_load > 0.0 {
            self.reference_load
        } else {
            REFERENCE_LOAD
        }
    }

    fn peak_slip(&self) -> f32 {
        let load_ratio = self.load / self.effective_reference_load();
        // Kunos interpolates the tangent of the peak angles at zero and reference load.
        let peak_0 = FRICTION_LIMIT_ANGLE.tan();
        let peak_ref = ((1.0 + FLEX_GAIN) * FRICTION_LIMIT_ANGLE).tan();
        (peak_0 + (load_ratio - 1.0) * (peak_ref - peak_0))
            * (1.0 + 0.75 * (self.friction - 1.0))
            / (1.0 + PRESSURE_FLEX_GAIN * self.pressure_ratio)
    }

    pub(super) fn brush_stiffness(&self, capacity: Vec2, dry_asphalt: bool) -> Vec2 {
        self.brush_stiffness_with_params(capacity, CompoundParams::for_dry_asphalt(dry_asphalt))
    }

    pub(super) fn brush_stiffness_with_params(
        &self,
        capacity: Vec2,
        params: &CompoundParams,
    ) -> Vec2 {
        // Derivative of the SCTM brush at zero slip.
        3.0 * capacity
            * vec2(
                COMBINED_STIFFNESS_X,
                self.lateral_stiffness_scale / params.lateral_peak_scale,
            )
            / self.peak_slip()
    }

    // Assetto Corsa's SCTM force law. Its longitudinal input is negative under braking.
    // Forces are returned in the same signed coordinates as the inputs.
    pub(super) fn solve(&self, slip_ratio: f32, slip_angle: f32, dry_asphalt: bool) -> Forces {
        self.solve_with_params(
            slip_ratio,
            slip_angle,
            CompoundParams::for_dry_asphalt(dry_asphalt),
        )
    }

    pub(super) fn solve_with_params(
        &self,
        slip_ratio: f32,
        slip_angle: f32,
        params: &CompoundParams,
    ) -> Forces {
        if self.load <= 0.0 || (slip_ratio == 0.0 && slip_angle == 0.0 && self.camber == 0.0) {
            return Forces::default();
        }
        let angle = slip_angle + self.camber.sin() * (CAMBER_GAIN * params.camber_gain_scale);
        let (lateral, longitudinal) = slip_angle.sin_cos();
        let sliding_speed = self.speed * lateral.hypot(slip_ratio * longitudinal);
        let grip = self.friction / (1.0 + sliding_speed * SPEED_SENSITIVITY);

        // The reference load exponents give sublinear force versus load.
        let reference_capacity =
            load_grip_with_params_for(self.load, self.effective_reference_load(), params);
        let load_capacity = reference_capacity * grip;
        let peak = self.peak_slip();
        let (lateral_grip, lateral_falloff) = if params.adjust_lateral_scrub_speed {
            // Keep the speed penalty up to the shoulder. Beyond it, reduce
            // the penalty from lateral scrubbing alone.
            let across = lateral.abs();
            let shoulder = (peak * params.lateral_peak_scale / self.lateral_stiffness_scale)
                .atan()
                .sin();
            let excess = (across - shoulder).max(0.0);
            let across = across - (1.0 - params.excess_lateral_slide) * excess;
            let sliding_speed = self.speed * across.hypot(slip_ratio * longitudinal);
            (
                self.friction / (1.0 + sliding_speed * SPEED_SENSITIVITY),
                params.lateral_falloff_level,
            )
        } else {
            (grip, params.lateral_falloff_level)
        };
        let mut lateral_capacity = reference_capacity.y * lateral_grip;
        let mut longitudinal_capacity = load_capacity.x;
        if slip_ratio < 0.0 {
            longitudinal_capacity *= BRAKING_GAIN * params.braking_gain_scale;
        }
        let signed_camber = if self.camber * angle >= 0.0 {
            -self.camber.abs()
        } else {
            self.camber.abs()
        };
        let camber_effect = signed_camber * DCAMBER.x - signed_camber.powi(2) * DCAMBER.y;
        lateral_capacity /= 1.0
            + if camber_effect <= -1.0 {
                -0.9
            } else {
                camber_effect
            };

        // Beyond a perpendicular slide, sin/cos would wrap the lateral force.
        let limit = std::f32::consts::FRAC_PI_2 - 1e-6;
        let tangent = angle.clamp(-limit, limit).tan();
        let slip = vec2(slip_ratio, tangent) / (1.0 + slip_ratio.max(-0.99999));
        let combined = slip.length();
        if combined == 0.0 {
            return Forces::default();
        }
        // Change the lateral brush stiffness inside the existing combined
        // force directions, so a stiffer tread keeps the same braking demand.
        let lateral_scale = self.lateral_stiffness_scale / params.lateral_peak_scale;
        let lateral_demand = vec2(slip.x, slip.y * lateral_scale).length();
        let normalized = bound_normalized_slip(lateral_demand / peak);
        let longitudinal_peak = peak / COMBINED_STIFFNESS_X;
        let longitudinal_falloff = if slip_ratio > 0.0 {
            params.drive_falloff_level
        } else {
            params.brake_falloff_level
        };
        let force = vec2(
            longitudinal_capacity
                * brush(
                    combined,
                    longitudinal_peak,
                    longitudinal_falloff,
                    params.falloff_speed,
                ),
            lateral_capacity
                * brush(
                    lateral_demand,
                    peak,
                    lateral_falloff,
                    params.falloff_speed,
                ),
        ) * (slip / combined);
        // The pneumatic trail falls through zero as the tread slides.
        let adhesion = (1.0 - 0.8 * normalized).clamp(0.0, 1.0);
        let trail = self.patch_length
            * 0.12
            * (1.1 * (3.0 - 2.0 * adhesion) * adhesion.powi(2) - 0.1)
            * self.speed.clamp(0.0, 1.0);
        Forces {
            force,
            aligning_moment: -force.y * trail,
            normalized_slip: normalized,
        }
    }
}

fn bound_normalized_slip(raw: f32) -> f32 {
    const KNEE: f32 = 10.0;
    if raw <= KNEE {
        raw
    } else {
        let span = MAX_NORMALIZED_SLIP - KNEE;
        MAX_NORMALIZED_SLIP - (span * span) / ((raw - KNEE) + span)
    }
}

fn brush(combined: f32, peak: f32, falloff_level: f32, falloff_speed: f32) -> f32 {
    if combined <= peak {
        1.0 - (1.0 - combined / peak).powi(3)
    } else {
        falloff_level + (1.0 - falloff_level) / (1.0 + (combined - peak) * falloff_speed)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dry_asphalt_preserves_lateral_force_at_high_load_and_slip() {
        let nominal = Contact {
            load: REFERENCE_LOAD,
            reference_load: REFERENCE_LOAD,
            speed: 25.0,
            camber: 0.0,
            friction: 1.0,
            pressure_ratio: 0.0,
            patch_length: 0.15,
            lateral_stiffness_scale: 1.0,
        };
        let near_center = |dry| nominal.solve(0.0, 0.04, dry).force;
        assert!(near_center(true).y > near_center(false).y);

        let heavy = Contact {
            load: 2.0 * REFERENCE_LOAD,
            ..nominal
        };
        let near_peak = (heavy.peak_slip() * DRY_ASPHALT_LATERAL_PEAK_SCALE).atan();
        let force = |angle, dry| heavy.solve(0.0, angle, dry).force.y;
        assert!(force(near_peak, true) > force(near_peak, false));
        assert!(force(0.45, true) > 1.12 * force(0.45, false));
        assert!(force(0.45, true) < force(near_peak, true));
        assert!(load_grip(heavy.load, true).y < 2.0 * load_grip(nominal.load, true).y);
        for ratio in [-1.0, -0.15, 0.15, 1.0] {
            let base = heavy.solve(ratio, 0.22, false);
            let dry = heavy.solve(ratio, 0.22, true);
            if ratio < 0.0 {
                assert_eq!(base.force.x, dry.force.x);
            } else {
                assert!(dry.force.x > base.force.x);
            }
            assert!(dry.normalized_slip > base.normalized_slip);
            let base_straight = heavy.solve(ratio, 0.0, false);
            let dry_straight = heavy.solve(ratio, 0.0, true);
            assert!((base_straight.normalized_slip - dry_straight.normalized_slip).abs() < 1e-6);
        }
        let stiffness = |dry| nominal.brush_stiffness(load_grip(nominal.load, dry), dry);
        assert_eq!(stiffness(false).x, stiffness(true).x);
        assert!(stiffness(true).y > stiffness(false).y);
        let at_peak = nominal.solve(
            0.0,
            (nominal.peak_slip() * DRY_ASPHALT_LATERAL_PEAK_SCALE).atan(),
            true,
        );
        assert!((at_peak.normalized_slip - 1.0).abs() < 1e-6);
    }

    #[test]
    fn lateral_stiffness_changes_the_slope_and_peak_angle() {
        let reference = Contact {
            load: REFERENCE_LOAD,
            reference_load: REFERENCE_LOAD,
            speed: 0.0,
            camber: 0.0,
            friction: 1.0,
            pressure_ratio: 0.0,
            patch_length: 0.15,
            lateral_stiffness_scale: 1.0,
        };
        let firmer = Contact {
            lateral_stiffness_scale: 1.15,
            ..reference
        };
        for dry in [false, true] {
            let capacity = load_grip(reference.load, dry);
            let base_stiffness = reference.brush_stiffness(capacity, dry);
            let firmer_stiffness = firmer.brush_stiffness(capacity, dry);
            assert_eq!(firmer_stiffness.x, base_stiffness.x);
            assert!((firmer_stiffness.y / base_stiffness.y - 1.15).abs() < 1e-6);
            for direction in [-1.0, 1.0] {
                let angle = direction * 0.0001;
                let base_force = reference.solve(0.0, angle, dry).force.y;
                let firmer_force = firmer.solve(0.0, angle, dry).force.y;
                assert!((firmer_force / base_force - 1.15).abs() < 0.001);
            }
            let peak_scale = if dry {
                DRY_ASPHALT_LATERAL_PEAK_SCALE
            } else {
                1.0
            };
            let peak = reference.peak_slip() * peak_scale;
            let original_peak = reference.solve(0.0, peak.atan(), dry);
            let firmer_peak = firmer.solve(0.0, (peak / 1.15).atan(), dry);
            assert!((firmer_peak.normalized_slip - 1.0).abs() < 1e-6);
            assert!((firmer_peak.force.y - original_peak.force.y).abs() < 0.01);
            assert_eq!(
                firmer.solve(-0.1, 0.0, dry).force,
                reference.solve(-0.1, 0.0, dry).force,
            );
        }
    }

    #[test]
    fn dry_asphalt_retains_drive_force_beyond_the_same_longitudinal_peak() {
        let contact = Contact {
            load: REFERENCE_LOAD,
            reference_load: REFERENCE_LOAD,
            speed: 15.0,
            camber: 0.0,
            friction: 1.0,
            pressure_ratio: 0.0,
            patch_length: 0.15,
            lateral_stiffness_scale: 1.0,
        };
        let force = |ratio, dry| contact.solve(ratio, 0.0, dry).force.x;
        let peak = contact.peak_slip() / COMBINED_STIFFNESS_X;
        let peak_ratio = peak / (1.0 - peak);
        assert_eq!(force(peak_ratio, true), force(peak_ratio, false));
        assert_eq!(force(-1.0, true), force(-1.0, false));
        assert!(force(1.0, true) > force(1.0, false));
        assert!(force(1.0, true) < force(peak_ratio, true));
    }

    #[test]
    fn matches_installed_kunos_sctm_force_samples() {
        // acs.exe / acs.pdb, SCTM::solve. Inputs use its native signed coordinates.
        let reference = Contact {
            load: 2843.0,
            reference_load: REFERENCE_LOAD,
            speed: 20.0,
            camber: 0.0,
            friction: 1.0,
            pressure_ratio: 0.0,
            patch_length: 0.15,
            lateral_stiffness_scale: 1.0,
        };
        let cases = [
            (&reference, -0.04, 0.0, vec3(-2890.2026, 0.0, 0.0)),
            (&reference, 0.04, 0.0, vec3(2608.5256, 0.0, 0.0)),
            (&reference, 0.0, -0.08, vec3(0.0, -3763.6758, 34.766876)),
            (
                &reference,
                -0.18,
                -0.12,
                vec3(-3439.6553, -2196.1252, -3.9530256),
            ),
            (
                &reference,
                -1.0,
                -0.17,
                vec3(-3530.478, -577.17206, -1.0389098),
            ),
            (
                &Contact {
                    load: 1000.0,
                    speed: 8.0,
                    camber: 0.055,
                    friction: 0.94,
                    pressure_ratio: 0.07,
                    patch_length: 0.09,
                    ..reference
                },
                0.02,
                -0.19,
                vec3(179.97154, -1524.1414, -1.6460727),
            ),
        ];
        for (contact, ratio, angle, expected) in cases {
            let result = contact.solve(ratio, angle, false);
            let actual = result.force.extend(result.aligning_moment);
            assert!(
                actual.abs_diff_eq(expected, 0.02),
                "{actual} versus {expected}"
            );
        }
    }

    #[test]
    fn locked_wheel_keeps_normalized_slip_bounded() {
        let contact = Contact {
            load: REFERENCE_LOAD,
            reference_load: REFERENCE_LOAD,
            speed: 25.0,
            camber: 0.0,
            friction: 1.0,
            pressure_ratio: 0.0,
            patch_length: 0.15,
            lateral_stiffness_scale: 1.25,
        };
        let locked = contact.solve(-1.0, -0.15, true);
        assert!(locked.normalized_slip.is_finite());
        assert!(locked.normalized_slip <= MAX_NORMALIZED_SLIP);
        assert!(locked.normalized_slip > 1.0);
    }

    #[test]
    fn compound_params_matches_legacy_flags_and_supports_custom_compounds() {
        let contact = Contact {
            load: 1.5 * REFERENCE_LOAD,
            reference_load: REFERENCE_LOAD,
            speed: 22.0,
            camber: -0.02,
            friction: 1.0,
            pressure_ratio: 0.0,
            patch_length: 0.15,
            lateral_stiffness_scale: 1.0,
        };
        assert_eq!(
            contact.solve(0.1, 0.15, false).force,
            contact.solve_with_params(0.1, 0.15, &CompoundParams::BASE).force
        );
        assert_eq!(
            contact.solve(0.1, 0.15, true).force,
            contact
                .solve_with_params(0.1, 0.15, &CompoundParams::DRY_ASPHALT)
                .force
        );
        let soft = CompoundParams {
            lateral_falloff_level: 0.99,
            ..CompoundParams::BASE
        };
        let base_slide = contact.solve_with_params(0.0, 0.45, &CompoundParams::BASE).force.y;
        let soft_slide = contact.solve_with_params(0.0, 0.45, &soft).force.y;
        assert!(soft_slide > base_slide);
    }

    #[test]
    fn carcass_scales_with_tire_type_and_vehicle_reference_load() {
        // 206 WRC dry tarmac matches the baseline exactly.
        let wrc_dry = Carcass::for_tires(Tires::DryTarmac, REFERENCE_LOAD);
        assert_eq!(wrc_dry.reference_load, REFERENCE_LOAD);
        assert_eq!(wrc_dry.rate_scale, 1.0);
        assert_eq!(wrc_dry.damping_scale, 1.0);
        assert_eq!(wrc_dry.vertical_rate(IDEAL_PRESSURE), vertical_rate(IDEAL_PRESSURE));
        assert_eq!(wrc_dry.vertical_damping(), DAMPING);

        // Tire type hierarchy for the same vehicle load.
        let ordered = [
            Tires::DryTarmac,
            Tires::WetTarmac,
            Tires::DryGravel,
            Tires::WetGravel,
            Tires::DryMud,
            Tires::WetMud,
            Tires::Snow,
        ];
        for pair in ordered.windows(2) {
            let a = Carcass::for_tires(pair[0], REFERENCE_LOAD);
            let b = Carcass::for_tires(pair[1], REFERENCE_LOAD);
            assert!(
                a.vertical_rate(IDEAL_PRESSURE) > b.vertical_rate(IDEAL_PRESSURE),
                "{:?} should be stiffer than {:?}",
                pair[0],
                pair[1]
            );
            assert!(
                a.vertical_damping() > b.vertical_damping(),
                "{:?} should have more damping than {:?}",
                pair[0],
                pair[1]
            );
        }

        // Vehicle mass / reference load hierarchy: 206 WRC > Stratos > Mini.
        let wrc_ref = REFERENCE_LOAD;
        let stratos_ref = REFERENCE_LOAD * (980.0 / 1230.0);
        let mini_ref = REFERENCE_LOAD * (690.0 / 1230.0);
        let wrc = Carcass::for_tires(Tires::DryGravel, wrc_ref);
        let stratos = Carcass::for_tires(Tires::DryGravel, stratos_ref);
        let mini = Carcass::for_tires(Tires::DryGravel, mini_ref);
        assert!(wrc.vertical_rate(IDEAL_PRESSURE) > stratos.vertical_rate(IDEAL_PRESSURE));
        assert!(stratos.vertical_rate(IDEAL_PRESSURE) > mini.vertical_rate(IDEAL_PRESSURE));
        assert!(wrc.vertical_damping() > stratos.vertical_damping());
        assert!(stratos.vertical_damping() > mini.vertical_damping());
    }
}
