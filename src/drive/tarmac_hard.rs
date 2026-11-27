use macroquad::prelude::*;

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
const PRESSURE_FLEX_GAIN: f32 = 0.5;
const PRESSURE_D_GAIN: f32 = 0.004;

// tcurve_slicksDTM90h.lut. Interpolation in temperature is linear.
const TEMPERATURE_CURVE: [(f32, f32); 11] = [
    (0.0, 0.92),
    (20.0, 0.94),
    (40.0, 0.97),
    (60.0, 0.995),
    (75.0, 1.0),
    (95.0, 1.0),
    (115.0, 0.98),
    (160.0, 0.95),
    (180.0, 0.95),
    (240.0, 0.80),
    (300.0, 0.60),
];

fn interpolate(curve: &[(f32, f32)], value: f32) -> f32 {
    let i = curve.partition_point(|&(x, _)| x <= value);
    let (x0, y0) = curve[i.saturating_sub(1)];
    if i > 0 && i < curve.len() {
        let (x1, y1) = curve[i];
        y0 + (y1 - y0) * ((value - x0) / (x1 - x0))
    } else {
        y0
    }
}

pub(super) fn grip_multiplier(pressure: f32, temperature: f32) -> f32 {
    interpolate(&TEMPERATURE_CURVE, temperature)
        / (1.0 + PRESSURE_D_GAIN * (pressure - IDEAL_PRESSURE).abs())
}

pub(super) fn rolling_pressure_gain(pressure: f32) -> f32 {
    1.0 + 0.55 * (IDEAL_PRESSURE / pressure - 1.0)
}

// Pure force capacity at the reference friction setting, before dynamic losses.
pub(super) fn load_grip(load: f32) -> Vec2 {
    1.44 * REFERENCE_LOAD
        * vec2(
            (load / REFERENCE_LOAD).powf(0.7809),
            (load / REFERENCE_LOAD).powf(0.7641),
        )
}

pub(super) fn vertical_rate(pressure: f32) -> f32 {
    (RATE + PRESSURE_RATE_GAIN * (pressure - RATE_REFERENCE_PRESSURE)).max(0.0)
}

pub(super) struct Contact {
    pub load: f32,
    pub speed: f32,
    pub camber: f32,
    pub friction: f32,
    pub pressure_ratio: f32,
    pub patch_length: f32,
    pub grain: f32,
    pub blister: f32,
}

pub(super) struct Forces {
    pub force: Vec2,
    pub aligning_moment: f32,
    pub normalized_slip: f32,
}

impl Contact {
    // Assetto Corsa's SCTM force law. Its longitudinal input is negative under braking.
    // Forces are returned in the same signed coordinates as the inputs.
    pub(super) fn solve(&self, slip_ratio: f32, slip_angle: f32, hold_drive_grip: bool) -> Forces {
        if self.load <= 0.0 || (slip_ratio == 0.0 && slip_angle == 0.0 && self.camber == 0.0) {
            return Forces {
                force: Vec2::ZERO,
                aligning_moment: 0.0,
                normalized_slip: 0.0,
            };
        }
        let load_ratio = self.load / REFERENCE_LOAD;
        let angle = slip_angle + self.camber.sin() * CAMBER_GAIN;
        let (lateral, longitudinal) = slip_angle.sin_cos();
        let sliding_speed = self.speed * lateral.hypot(slip_ratio * longitudinal);
        let blister_loss = 1.0 + 0.2 * (self.blister * 0.01).clamp(0.0, 1.0);
        let grip = self.friction / ((1.0 + sliding_speed * SPEED_SENSITIVITY) * blister_loss);

        // The reference load exponents give sublinear force versus load.
        let reference_capacity = load_grip(self.load);
        let load_capacity = reference_capacity * grip;
        let mut lateral_capacity = load_capacity.y;
        let hold_drive_grip = hold_drive_grip && slip_ratio > 0.0;
        let mut longitudinal_capacity = if hold_drive_grip {
            let lateral_loss = 1.0 + self.speed * lateral.abs() * SPEED_SENSITIVITY;
            reference_capacity.x * (self.friction / (lateral_loss * blister_loss))
        } else {
            load_capacity.x
        };
        if slip_ratio < 0.0 {
            longitudinal_capacity *= BRAKING_GAIN;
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

        // Kunos interpolates the tangent of the peak angles at zero and reference load.
        let peak_0 = FRICTION_LIMIT_ANGLE.tan();
        let peak_ref = ((1.0 + FLEX_GAIN) * FRICTION_LIMIT_ANGLE).tan();
        let peak = (peak_0 + (load_ratio - 1.0) * (peak_ref - peak_0))
            * (1.0 + 0.75 * (self.friction - 1.0))
            * (1.0 + self.grain * 0.01)
            / (1.0 + PRESSURE_FLEX_GAIN * self.pressure_ratio);
        // Beyond a perpendicular slide, sin/cos would wrap the lateral force.
        let limit = std::f32::consts::FRAC_PI_2 - 1e-6;
        let tangent = angle.clamp(-limit, limit).tan();
        let slip = vec2(slip_ratio, tangent) / (1.0 + slip_ratio.max(-0.99999));
        let combined = slip.length();
        if combined == 0.0 {
            return Forces {
                force: Vec2::ZERO,
                aligning_moment: 0.0,
                normalized_slip: 0.0,
            };
        }
        let normalized = combined / peak;
        let longitudinal_peak = peak / COMBINED_STIFFNESS_X;
        let longitudinal_slip = if hold_drive_grip {
            combined.min(longitudinal_peak)
        } else {
            combined
        };
        let force = vec2(
            longitudinal_capacity * brush(longitudinal_slip, longitudinal_peak),
            lateral_capacity * brush(combined, peak),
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

fn brush(combined: f32, peak: f32) -> f32 {
    if combined <= peak {
        1.0 - (1.0 - combined / peak).powi(3)
    } else {
        FALLOFF_LEVEL + (1.0 - FALLOFF_LEVEL) / (1.0 + (combined - peak) * FALLOFF_SPEED)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fixed_tire_conditions_give_optimum_grip() {
        assert_eq!(grip_multiplier(IDEAL_PRESSURE, IDEAL_TEMPERATURE), 1.0);
        assert_eq!(rolling_pressure_gain(IDEAL_PRESSURE), 1.0);
    }

    #[test]
    fn matches_installed_kunos_sctm_force_samples() {
        // acs.exe / acs.pdb, SCTM::solve. Inputs use its native signed coordinates.
        let reference = Contact {
            load: 2843.0,
            speed: 20.0,
            camber: 0.0,
            friction: 1.0,
            pressure_ratio: 0.0,
            patch_length: 0.15,
            grain: 0.0,
            blister: 0.0,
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
                    load: 4800.0,
                    speed: 35.0,
                    camber: -0.025,
                    friction: 0.75,
                    pressure_ratio: -0.12,
                    patch_length: 0.18,
                    grain: 2.0,
                    blister: 3.0,
                },
                0.12,
                0.09,
                vec3(3646.3604, 2521.3845, 1.6304057),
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
            (
                &Contact {
                    load: 1200.0,
                    speed: 2.0,
                    camber: -0.08,
                    friction: 0.95,
                    pressure_ratio: 0.1,
                    patch_length: 0.1,
                    grain: 4.0,
                    blister: 12.0,
                },
                0.06,
                0.01,
                vec3(1617.9775, -14.723281, 0.12243879),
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
}
