use macroquad::prelude::*;

use super::{
    Tires,
    physics::STEP,
    suspension::Wheel,
    tarmac_hard::{self, Contact},
    terrain::{
        ASPHALT, GRAINY_SNOW, ICE, PACKED_SNOW, ROCK, SNOW_BANK, SNOW_FIELD, SNOW_SCRUB, is_road,
    },
};

const SOIL_PLOWING: f32 = 0.95;
const GRASS_PLOWING: f32 = 1.25 * 0.5;
const LOOSE_GROUND_YIELD_LOAD: f32 = 1.55 * tarmac_hard::REFERENCE_LOAD;
const SOIL_YIELD: f32 = 0.46;
const GRASS_YIELD: f32 = 0.52;
const DRY_TARMAC_GRIP_GAIN: f32 = 1.03;
const SNOW_ON_ASPHALT_GRIP_GAIN: f32 = 0.85;
const GRAVEL_ON_DIRT_GRIP_GAIN: f32 = 0.90;
const SNOW_BASE_TREAD_GRIP: f32 = 0.95;

#[derive(Clone, Copy)]
pub(super) struct Surface {
    grip: f32,
    grip_gain: f32,
    plowing: f32,
    tread_shear: f32,
    grass: bool,
    soil_yield: f32,
    stud_slope: f32,
}

impl Surface {
    pub fn from_id(id: u16, tires: Tires) -> Self {
        // Keep the existing tread grip proxies. Finland 1's surface groups for
        // plowing come from matching the HPC faces to the rendered materials.
        let grip = match id {
            13 => 0.75,
            PACKED_SNOW => 0.52,
            GRAINY_SNOW => 0.42,
            ICE => 0.34,
            SNOW_BANK => 0.32,
            SNOW_FIELD | SNOW_SCRUB => 0.39,
            ROCK => 0.65,
            id if is_road(id) => 1.0,
            _ => 0.60,
        };
        // Relative tread grip on dry Finland 1, calibrated against the existing
        // gravel baseline. The contact still uses the same carcass and brush.
        let [gravel, soil, grass] = match tires {
            Tires::DryTarmac => [0.80, 0.73, 0.68],
            Tires::WetTarmac => [0.86, 0.79, 0.76],
            Tires::DryGravel => [1.00, 1.00, 1.00],
            Tires::WetGravel => [0.95, 1.04, 1.00],
            Tires::DryMud => [0.88, 1.10, 1.07],
            Tires::WetMud => [0.83, 1.05, 1.10],
            Tires::Snow => [0.68, 0.74, 0.83],
        };
        let is_grass = matches!(id, 21 | 22 | 32);
        // Initial estimates for a studded winter tire relative to the other
        // compounds. Ice carries tire grip only, without loose-snow resistance.
        let winter_grip = match tires {
            Tires::Snow => SNOW_BASE_TREAD_GRIP,
            Tires::DryTarmac | Tires::WetTarmac => 0.48,
            _ => 0.64,
        };
        let (tread, plowing, soil_yield) = match id {
            ICE => (winter_grip, 0.0, 0.0),
            PACKED_SNOW => (winter_grip, 0.19, 0.32),
            GRAINY_SNOW => (winter_grip, 0.40, 0.39),
            SNOW_BANK => (winter_grip, 0.83, 0.52),
            SNOW_FIELD => (winter_grip, 0.56, 0.44),
            SNOW_SCRUB => (winter_grip, 0.64, 0.47),
            13 | 19 => (gravel, 0.68, 0.38), // Gravel and packed dirt.
            26 | 46 | 47 | 50 => (soil, SOIL_PLOWING, SOIL_YIELD),
            // Mix the ordinary soil and grass resistance at the transition.
            38 | 48 => (
                (soil + grass) * 0.5,
                (SOIL_PLOWING + GRASS_PLOWING) * 0.5,
                (SOIL_YIELD + GRASS_YIELD) * 0.5,
            ),
            21 | 22 | 32 => (grass * 0.5, GRASS_PLOWING, GRASS_YIELD),
            _ => (1.0, 0.0, 0.0),
        };
        Self {
            grip: grip * tread,
            grip_gain: match (tires, id) {
                (Tires::DryTarmac, _) => DRY_TARMAC_GRIP_GAIN,
                (Tires::Snow, ASPHALT) => SNOW_ON_ASPHALT_GRIP_GAIN,
                (Tires::DryGravel | Tires::WetGravel, 19 | 26 | 46 | 47 | 50) => {
                    GRAVEL_ON_DIRT_GRIP_GAIN
                }
                _ => 1.0,
            },
            plowing,
            tread_shear: if plowing > 0.0 { 0.32 * tread } else { 0.0 },
            grass: is_grass,
            soil_yield: 1.65 * soil_yield,
            // Added fraction of longitudinal capacity per unit of drive slip.
            stud_slope: if tires == Tires::Snow {
                match id {
                    ICE => 1.06,
                    PACKED_SNOW => 0.91,
                    GRAINY_SNOW => 0.44,
                    SNOW_BANK | SNOW_FIELD | SNOW_SCRUB => 0.19,
                    _ => 0.0,
                }
            } else {
                0.0
            },
        }
    }

    fn load_efficiency(self, load: f32) -> f32 {
        // Extra normal load above the yield threshold progressively moves the
        // loose material instead of contributing proportionally to grip. The
        // curve joins the original response with a continuous slope.
        let overload = (load / LOOSE_GROUND_YIELD_LOAD - 1.0).max(0.0);
        (1.0 + self.soil_yield * overload * (overload / (1.0 + overload))).recip()
    }

    fn loose_ground_force(
        self,
        velocity: Vec2,
        speed: f32,
        effective_load: f32,
        tread_speed: f32,
    ) -> f32 {
        if self.plowing == 0.0 {
            return 0.0;
        }
        // Tread blocks shear loose material at moderate slip angles. At wider
        // angles the tire pushes soil sideways across its full width.
        let transverse = velocity.y.abs() / speed.max(1.0);
        let shear = ((transverse - 0.10) / 0.36).clamp(0.0, 1.0);
        let shear = shear * shear * (3.0 - 2.0 * shear);
        let plowing = ((transverse - 0.38) / 0.62).clamp(0.0, 1.0);
        let plowing = plowing * plowing * (3.0 - 2.0 * plowing);
        let sidewall = if self.grass {
            // The sidewall digs into grass only in the last eight degrees of a slide.
            let angle = velocity.y.abs().atan2(velocity.x.abs());
            let bite = ((angle - 82.0_f32.to_radians()) / 8.0_f32.to_radians()).clamp(0.0, 1.0);
            2.0 * bite * bite * (3.0 - 2.0 * bite)
        } else {
            0.0
        };
        // A spinning tread sheds the loose material that it would otherwise
        // push across the ground. Compare speed magnitudes so a locked wheel
        // retains its lateral resistance in either direction of travel.
        let soil = self.tread_shear * shear * (1.0 - plowing) + self.plowing * plowing;
        let lateral_reduction = if self.grass {
            0.0
        } else {
            let spin_excess = (tread_speed.abs() - velocity.x.abs()).max(0.0);
            let reference_speed = (0.28 * velocity.x).hypot(0.08 * velocity.y).max(0.6);
            let lateral_share = reference_speed / reference_speed.hypot(2.5 * spin_excess);
            // Reserve this unloading of the soil for a wide slide. In a
            // normal drift the driver still needs the lower-angle build-up.
            let onset = 48.0_f32.to_radians().sin();
            let full = 68.0_f32.to_radians().sin();
            let broadside = ((transverse - onset) / (full - onset)).clamp(0.0, 1.0);
            broadside * broadside * (3.0 - 2.0 * broadside) * (1.0 - lateral_share)
        };
        let coefficient = soil * (1.0 - lateral_reduction) + sidewall;
        let speed_gain = ((speed - 1.0) / 3.0).clamp(0.0, 1.0);
        -velocity.y.signum() * effective_load * coefficient * speed_gain * self.grip_gain
    }
}

#[derive(Clone, Copy, Default)]
pub(super) struct TireForces {
    pub force: Vec2,
    pub aligning_moment: f32,
    pub rolling_torque: f32,
    pub slip_ratio: f32,
    pub slip_angle: f32,
    pub slip_speed: f32,
    pub tread_speed: f32,
    pub normalized_slip: f32,
}

pub(super) struct WheelRotation {
    free_spin: f32,
    brake_step: f32,
    step_over_inertia: f32,
}

impl WheelRotation {
    #[cfg(test)]
    pub fn new(spin: f32, front: bool, drive_torque: f32, brake_torque: f32) -> Self {
        Self::with_inertia(
            spin,
            tarmac_hard::INERTIA[usize::from(!front)],
            drive_torque,
            brake_torque,
        )
    }

    pub fn with_inertia(spin: f32, inertia: f32, drive_torque: f32, brake_torque: f32) -> Self {
        let step_over_inertia = STEP / inertia;
        Self {
            free_spin: spin + drive_torque * step_over_inertia,
            brake_step: brake_torque * step_over_inertia,
            step_over_inertia,
        }
    }

    pub fn spin_rate(&self, reaction_torque: f32, rolling_torque: f32) -> f32 {
        let spin = self.free_spin - reaction_torque * self.step_over_inertia;
        let resistance = self.brake_step + rolling_torque * self.step_over_inertia;
        spin.signum() * (spin.abs() - resistance).max(0.0)
    }
}

#[derive(Clone, Copy)]
pub(super) struct Patch {
    pub surface: Surface,
    pub grip_scale: f32,
    pub speed: Vec2,
    pub lateral_response: f32,
    pub load: f32,
    pub free_radius: f32,
    pub loaded_radius: f32,
    pub camber: f32,
}

impl Patch {
    pub fn solve(self, wheel: &mut Wheel, rotation: &WheelRotation) -> TireForces {
        let speed = self.speed.length();
        let direction = if self.speed.x == 0.0 {
            rotation.free_spin.signum()
        } else {
            self.speed.x.signum()
        };
        let pressure = tarmac_hard::IDEAL_PRESSURE;
        let load_efficiency = self.surface.load_efficiency(self.load);
        // The brush already loses efficiency with load. The additional soil
        // reaction has no such falloff of its own, so apply the full reduction there.
        let friction = self.surface.grip
            * load_efficiency.sqrt()
            * self.grip_scale
            * tarmac_hard::grip_multiplier(pressure, tarmac_hard::IDEAL_TEMPERATURE);
        let patch_length = 2.0
            * (self.free_radius.powi(2) - self.loaded_radius.powi(2))
                .max(0.0)
                .sqrt();
        let contact = Contact {
            load: self.load,
            speed,
            camber: self.camber,
            friction,
            pressure_ratio: pressure / tarmac_hard::IDEAL_PRESSURE - 1.0,
            patch_length,
            // At the fixed optimal temperature neither thermal defect develops.
            grain: 0.0,
            blister: 0.0,
        };

        let relaxed = wheel.relaxed_slip;
        // V10 blends the relaxation length with load and the previous step's
        // normalized slip. Linear slip velocity regularizes the standstill case.
        let length_at_limit = 2.0 * (0.7 + 0.3 * self.load / tarmac_hard::REFERENCE_LOAD);
        let blend = wheel.normalized_slip.clamp(0.0, 1.0);
        let length =
            tarmac_hard::RELAXATION_LENGTH * (length_at_limit + blend * (1.0 - length_at_limit));
        let response = (speed * STEP / length).clamp(0.04, 1.0);
        let rolling = tarmac_hard::ROLLING_RESISTANCE;
        let rr_pressure = tarmac_hard::rolling_pressure_gain(pressure);
        let rolling_torque = |spin: f32, normalized_slip: f32| {
            let spin = spin.abs();
            let tread = spin * self.free_radius;
            if spin <= 1.0 {
                return 0.0;
            }
            let slip = if spin > 20.0 {
                normalized_slip.clamp(0.0, 1.0)
            } else {
                0.0
            };
            0.001
                * self.load
                * self.free_radius
                * (rolling.x + rolling.y * tread.powi(2))
                * rr_pressure
                * (1.0 + 0.001 * rolling.z * rr_pressure * slip)
        };

        // Implicit integration against the wheel inertia. At very low speed also
        // account for the chassis acceleration at this patch during the step.
        let old_rr = rolling_torque(wheel.spin_rate, wheel.normalized_slip);
        let raw_ratio = |along_slip: f32| {
            if speed < 1.0 {
                0.5 * along_slip
            } else if self.speed.x != 0.0 {
                along_slip / self.speed.x.abs()
            } else {
                0.0
            }
        };
        let slips_at = |longitudinal_force: f32, lateral_force: f32| {
            let spin = rotation.spin_rate(longitudinal_force * self.loaded_radius, old_rr);
            let along_slip = spin * self.free_radius - self.speed.x;
            let across_speed = self.speed.y + lateral_force * self.lateral_response;
            let raw_slip = if speed < 1.0 {
                vec2(
                    raw_ratio(along_slip).clamp(-1.0, 1.0),
                    (-5.5 * across_speed).clamp(-1.0, 1.0),
                )
            } else {
                vec2(
                    raw_ratio(along_slip),
                    -across_speed.atan2(self.speed.x.abs()),
                )
            };
            (relaxed + response * (raw_slip - relaxed), along_slip)
        };
        let capacity = tarmac_hard::load_grip(self.load).x * friction;
        let studded = self.surface.stud_slope > 0.0;
        let stud_reference_speed = self.speed.x.abs().max(2.0);
        let at = |x, y| {
            let (slip, along_slip) = slips_at(x, y);
            let drive_slip = slip.x * direction;
            let mut output = contact.solve(drive_slip, slip.y, studded);
            let stud_slip = along_slip * direction / stud_reference_speed;
            if studded && stud_slip > 0.0 {
                let gain = self.surface.stud_slope * stud_slip;
                let limit = std::f32::consts::FRAC_PI_2 - 1e-6;
                let across = slip.y.clamp(-limit, limit).tan();
                let traction_share = stud_slip / stud_slip.hypot(across);
                output.force.x += capacity * gain * traction_share;
                let lateral_share = 1.0 - (gain / (1.0 + gain)) * traction_share.powi(2);
                output.force.y *= lateral_share;
                output.aligning_moment *= lateral_share;
            }
            output.force *= self.surface.grip_gain;
            output.force.x *= direction;
            output.aligning_moment *= self.surface.grip_gain;
            output
        };

        let brush_limit = capacity * tarmac_hard::BRAKING_GAIN * self.surface.grip_gain;
        let solve_x = |y| {
            let initial = at(0.0, y).force.x;
            if initial == 0.0 {
                return 0.0;
            }
            // On drive, the free-spinning wheel gives the upper bound for
            // this step: reaction torque can only reduce its drive slip.
            let mut far = if studded && initial * direction > 0.0 {
                initial
            } else {
                brush_limit * initial.signum()
            };
            let mut near = 0.0;
            for _ in 0..14 {
                let x = (near + far) * 0.5;
                if (at(x, y).force.x - x) * initial > 0.0 {
                    near = x;
                } else {
                    far = x;
                }
            }
            (near + far) * 0.5
        };
        let mut x = solve_x(0.0);
        let mut y = at(x, 0.0).force.y;
        if self.lateral_response > 0.0 && y != 0.0 {
            let mut near = 0.0;
            let mut far = y;
            for _ in 0..12 {
                let trial = (near + far) * 0.5;
                if (at(x, trial).force.y - trial) * y > 0.0 {
                    near = trial;
                } else {
                    far = trial;
                }
            }
            y = (near + far) * 0.5;
            x = solve_x(y);
        }
        let output = at(x, y);
        if self.lateral_response == 0.0 {
            y = output.force.y;
        }
        wheel.relaxed_slip = slips_at(x, y).0;
        wheel.normalized_slip = output.normalized_slip;
        wheel.spin_rate = rotation.spin_rate(x * self.loaded_radius, old_rr);
        let tread_speed = wheel.spin_rate * self.free_radius;
        let slip_velocity = tread_speed - self.speed.x;
        let ground_force = self.surface.loose_ground_force(
            self.speed,
            speed,
            self.load * load_efficiency,
            tread_speed,
        );
        TireForces {
            force: vec2(x, y + ground_force),
            aligning_moment: output.aligning_moment,
            rolling_torque: old_rr,
            slip_ratio: raw_ratio(slip_velocity),
            slip_angle: -self.speed.y.atan2(self.speed.x.abs()),
            slip_speed: slip_velocity.hypot(self.speed.y),
            tread_speed,
            normalized_slip: output.normalized_slip,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn patch(speed: Vec2) -> Patch {
        Patch {
            speed,
            surface: Surface::from_id(13, Tires::DryGravel),
            grip_scale: 1.0,
            lateral_response: 0.0,
            load: tarmac_hard::REFERENCE_LOAD,
            free_radius: tarmac_hard::RADIUS,
            loaded_radius: 0.310,
            camber: 0.0,
        }
    }

    #[test]
    fn winter_studs_increase_longitudinal_grip_linearly_with_drive_slip() {
        let solve = |surface, ratio: f32, angle: f32, direction: f32| {
            let speed = vec2(15.0 * direction, 15.0 * angle.tan());
            let spin = speed.x * (1.0 + ratio) / tarmac_hard::RADIUS;
            let mut wheel = Wheel {
                spin_rate: spin,
                relaxed_slip: vec2(ratio * direction, -angle),
                normalized_slip: 1.0,
                ..Wheel::default()
            };
            Patch {
                surface,
                ..patch(speed)
            }
            .solve(&mut wheel, &WheelRotation::new(spin, true, 0.0, 0.0))
        };
        let force =
            |surface, ratio, angle, direction| solve(surface, ratio, angle, direction).force;
        let ice = Surface::from_id(ICE, Tires::Snow);
        let packed = Surface::from_id(PACKED_SNOW, Tires::Snow);
        let grainy = Surface::from_id(GRAINY_SNOW, Tires::Snow);
        let deep = Surface::from_id(SNOW_BANK, Tires::Snow);
        let baseline = |surface| Surface {
            stud_slope: 0.0,
            ..surface
        };
        let straight = |surface, ratio| force(surface, ratio, 0.0, 1.0).x;
        // Include the 15–21° drift angles and wheelspin beyond 100% from Sweden.
        for (id, surface) in [
            (ICE, ice),
            (PACKED_SNOW, packed),
            (GRAINY_SNOW, grainy),
            (SNOW_BANK, deep),
        ] {
            for angle in [0.0_f32, 15.0, 21.0, 45.0] {
                let traction = |ratio| force(surface, ratio, angle.to_radians(), 1.0).x;
                let mut previous = traction(0.0);
                for step in 1..=160 {
                    let ratio = step as f32 * 0.025;
                    let current = traction(ratio);
                    assert!(
                        current + 0.5 >= previous,
                        "{id}, {angle}°, {ratio}: {previous} -> {current}"
                    );
                    previous = current;
                }
                assert!(traction(1.5) > traction(0.4));
                assert!(traction(8.0) > traction(4.0));
            }
            // In a straight line, past the peak of the tread, equal increases
            // in actual slip give equal increases in longitudinal force.
            let [low, mid, high] = [0.4, 1.5, 4.0].map(|ratio| solve(surface, ratio, 0.0, 1.0));
            let slope = |a: TireForces, b: TireForces| {
                (b.force.x - a.force.x) / (b.slip_ratio - a.slip_ratio)
            };
            assert!((slope(low, mid) - slope(mid, high)).abs() < 1.0);
            assert_eq!(straight(surface, -1.0), straight(baseline(surface), -1.0));
            assert!((force(surface, 0.4, 0.0, -1.0).x + straight(surface, 0.4)).abs() < 0.01);
        }
        let extra = |surface, ratio| straight(surface, ratio) - straight(baseline(surface), ratio);
        let relative_gain = |surface| extra(surface, 0.85) / straight(baseline(surface), 0.85);
        assert!(relative_gain(ice) > relative_gain(packed));
        assert!(extra(packed, 0.22) > extra(grainy, 0.22));
        assert!(extra(grainy, 0.22) > extra(deep, 0.22));
        let corner = force(packed, 0.22, 0.18, 1.0);
        let no_studs = force(baseline(packed), 0.22, 0.18, 1.0);
        assert!(corner.x > no_studs.x && corner.x < straight(packed, 0.22));
        assert!(corner.y < 0.0 && corner.y.abs() < no_studs.y.abs());
        for tires in Tires::ALL.into_iter().filter(|tires| *tires != Tires::Snow) {
            assert_eq!(Surface::from_id(ICE, tires).stud_slope, 0.0);
        }
        assert_eq!(Surface::from_id(13, Tires::Snow).stud_slope, 0.0);
    }

    #[test]
    fn winter_tuning_trades_low_slip_grip_for_high_slip_traction() {
        let forward_speed = 15.0;
        let traction = |surface, slip: f32| {
            let spin = forward_speed * (1.0 + slip) / tarmac_hard::RADIUS;
            let mut wheel = Wheel {
                spin_rate: spin,
                relaxed_slip: vec2(slip, 0.0),
                ..Wheel::default()
            };
            let rotation = WheelRotation::with_inertia(spin, f32::INFINITY, 0.0, 0.0);
            Patch {
                surface,
                ..patch(vec2(forward_speed, 0.0))
            }
            .solve(&mut wheel, &rotation)
            .force
            .x
        };
        for (id, old_grip, old_slope) in [
            (ICE, 0.34, 0.72),
            (PACKED_SNOW, 0.52, 0.58),
            (GRAINY_SNOW, 0.42, 0.24),
            (SNOW_BANK, 0.32, 0.07),
        ] {
            let tuned = Surface::from_id(id, Tires::Snow);
            let previous = Surface {
                grip: old_grip,
                stud_slope: old_slope,
                ..tuned
            };
            let change = |slip| 100.0 * (traction(tuned, slip) / traction(previous, slip) - 1.0);
            let low = change(0.15);
            let strong = change(1.0);
            assert!(low < 0.0 && strong > 0.0, "{id}: {low:.1}%, {strong:.1}%");
            println!("{id}: 15% slip {low:+.1}%, 100% slip {strong:+.1}%");
        }
    }

    #[test]
    fn winter_studs_settle_to_the_same_slip_under_constant_drive_torque() {
        let patch = Patch {
            surface: Surface::from_id(PACKED_SNOW, Tires::Snow),
            ..patch(vec2(15.0, 0.0))
        };
        let drive_torque = 950.0;
        let settled = |initial_slip| {
            let mut wheel = Wheel {
                spin_rate: patch.speed.x * (1.0 + initial_slip) / patch.free_radius,
                relaxed_slip: vec2(initial_slip, 0.0),
                ..Wheel::default()
            };
            let mut result = TireForces::default();
            for _ in 0..360 {
                let rotation = WheelRotation::new(wheel.spin_rate, true, drive_torque, 0.0);
                result = patch.solve(&mut wheel, &rotation);
            }
            let reaction = result.force.x * patch.loaded_radius + result.rolling_torque;
            assert!((reaction - drive_torque).abs() < 1.0, "{reaction} N·m");
            result.slip_ratio
        };
        let from_below = settled(0.0);
        let from_above = settled(2.0);
        println!("Equilibrium slip: {from_below:.3} / {from_above:.3}");
        assert!(from_below > 0.1 && from_above < 2.0);
        assert!((from_below - from_above).abs() < 0.001);
    }

    #[test]
    fn winter_surfaces_distinguish_studs_ice_and_snow_resistance() {
        let on = |id| Surface::from_id(id, Tires::Snow);
        let ice = on(ICE);
        let packed = on(PACKED_SNOW);
        assert!(packed.grip > ice.grip);
        for id in [
            ICE,
            PACKED_SNOW,
            GRAINY_SNOW,
            SNOW_BANK,
            SNOW_FIELD,
            SNOW_SCRUB,
        ] {
            assert!(on(id).grip > Surface::from_id(id, Tires::DryGravel).grip);
            assert!(on(id).grip > Surface::from_id(id, Tires::DryTarmac).grip);
        }
        let across = |surface: Surface| {
            surface.loose_ground_force(Vec2::Y * 12.0, 12.0, tarmac_hard::REFERENCE_LOAD, 0.0)
        };
        assert_eq!(across(ice), 0.0);
        assert!(across(packed) < 0.0);
        assert!(across(on(SNOW_BANK)) < across(on(SNOW_FIELD)));
        assert!(across(on(SNOW_FIELD)) < across(on(GRAINY_SNOW)));
        assert!(across(on(GRAINY_SNOW)) < across(packed));

        // Loaded, moderate slides at the angles observed in the Sweden run.
        for degrees in [20.0_f32, 27.0, 34.0] {
            let angle = degrees.to_radians();
            let speed = Vec2::from_angle(angle) * 18.0;
            let force = |surface| {
                let spin = speed.x / tarmac_hard::RADIUS;
                let mut wheel = Wheel {
                    relaxed_slip: vec2(0.0, -angle),
                    spin_rate: spin,
                    ..Wheel::default()
                };
                Patch {
                    surface,
                    ..patch(speed)
                }
                .solve(&mut wheel, &WheelRotation::new(spin, true, 0.0, 0.0))
                .force
                .y
                .abs()
            };
            let verge = force(on(SNOW_BANK));
            let grainy = force(on(GRAINY_SNOW));
            let old_grainy = force(Surface { grip: 0.28, ..ice });
            let ice_force = force(ice);
            println!(
                "{degrees:.0}° : ancienne neige {old_grainy:.0} N, neige granuleuse {grainy:.0} N, bordure {verge:.0} N, glace {ice_force:.0} N"
            );
            assert!(
                ((0.80 * verge)..=(1.25 * verge)).contains(&grainy),
                "À {degrees}°, neige granuleuse {grainy:.0} N, bordure {verge:.0} N"
            );
            assert!(grainy > 1.50 * old_grainy);
            assert!(ice_force < 0.75 * grainy);
        }
    }

    #[test]
    fn grip_gain_scales_both_axes_for_the_selected_tires_and_surfaces() {
        let speed = vec2(2.0, 18.0);
        let force = |surface| {
            let mut wheel = Wheel {
                relaxed_slip: vec2(-1.0, -speed.y.atan2(speed.x)),
                ..Wheel::default()
            };
            let rotation = WheelRotation::new(0.0, true, 0.0, 5000.0);
            Patch {
                surface,
                ..patch(speed)
            }
            .solve(&mut wheel, &rotation)
            .force
        };
        for id in [
            ASPHALT,
            13,
            19,
            21,
            22,
            26,
            32,
            38,
            46,
            47,
            48,
            50,
            PACKED_SNOW,
            u16::MAX,
        ] {
            for tires in Tires::ALL {
                let gain = match (tires, id) {
                    (Tires::DryTarmac, _) => 1.03,
                    (Tires::Snow, ASPHALT) => 0.85,
                    (Tires::DryGravel | Tires::WetGravel, 19 | 26 | 46 | 47 | 50) => 0.90,
                    _ => 1.0,
                };
                let surface = Surface::from_id(id, tires);
                let baseline = force(Surface {
                    grip_gain: 1.0,
                    ..surface
                });
                assert!(baseline.cmplt(Vec2::ZERO).all(), "{id}: {baseline}");
                assert!(
                    force(surface).abs_diff_eq(baseline * gain, 0.01),
                    "{id}: {tires:?}"
                );
            }
        }
    }

    #[test]
    fn braking_torque_locks_either_direction_and_release_spins_the_wheel_back_up() {
        for speed in [15.0, -15.0] {
            let mut wheel = Wheel {
                spin_rate: speed / tarmac_hard::RADIUS,
                ..Wheel::default()
            };
            let mut step = |brake| {
                let rotation = WheelRotation::new(wheel.spin_rate, true, 0.0, brake);
                patch(vec2(speed, 0.0)).solve(&mut wheel, &rotation)
            };
            for _ in 0..24 {
                step(1700.0);
            }
            let locked = step(1700.0);
            assert_eq!(locked.slip_ratio, -speed.signum());
            assert!(locked.force.x * speed < 0.0);
            for _ in 0..36 {
                step(0.0);
            }
            assert!(step(0.0).slip_ratio.abs() < 0.003);
        }
    }

    #[test]
    fn lateral_force_builds_with_distance() {
        let mut wheel = Wheel {
            spin_rate: 5.0 / tarmac_hard::RADIUS,
            ..Wheel::default()
        };
        let mut step = || {
            let rotation = WheelRotation::new(wheel.spin_rate, true, 0.0, 0.0);
            patch(vec2(5.0, 0.4)).solve(&mut wheel, &rotation).force.y
        };
        let first = step();
        let second = step();
        assert!(second < first && first < 0.0, "{first} / {second}");
    }

    #[test]
    fn loose_ground_resists_a_wide_slide_even_with_locked_wheels() {
        let mut previous = [0.0; 3];
        for degrees in [25.0_f32, 40.0, 55.0, 75.0, 90.0] {
            let angle = degrees.to_radians();
            let speed = vec2(angle.cos().max(0.0), angle.sin()) * 20.0;
            let mut resistance = [0.0; 3];
            for (i, id) in [13, 46, 21].into_iter().enumerate() {
                let surface = Surface::from_id(id, Tires::DryGravel);
                let solve = |speed: Vec2, surface| {
                    let mut wheel = Wheel {
                        relaxed_slip: vec2(-speed.x.signum(), -speed.y.signum() * angle),
                        ..Wheel::default()
                    };
                    let rotation = WheelRotation::new(0.0, true, 0.0, 5000.0);
                    Patch {
                        surface,
                        ..patch(speed)
                    }
                    .solve(&mut wheel, &rotation)
                    .force
                };
                let base = solve(
                    speed,
                    Surface {
                        plowing: 0.0,
                        tread_shear: 0.0,
                        grass: false,
                        ..surface
                    },
                );
                let force = solve(speed, surface);
                assert_eq!(force.x, base.x);
                assert!(
                    force.y < 0.0 && -force.y > previous[i],
                    "{id} at {degrees}°: {force}"
                );
                assert!(solve(-speed, surface).abs_diff_eq(-force, 0.01));
                previous[i] = -force.y;
                // Compare the ground profiles independently of their tire grip gains.
                resistance[i] = (base.y - force.y) / surface.grip_gain;
            }
            assert!(resistance[1] > resistance[0]);
            if degrees < 82.0 {
                assert!(resistance[2] < resistance[0]);
            } else {
                assert!(resistance[2] > 2.0 * resistance[1]);
            }
        }

        let grass = Surface::from_id(21, Tires::DryGravel);
        assert_eq!(grass.grip, 0.30);
        assert_eq!(
            grass.loose_ground_force(vec2(0.0, 0.4), 0.4, 3000.0, 0.0),
            0.0
        );
        assert_eq!(
            grass.loose_ground_force(vec2(20.0, 0.0), 20.0, 3000.0, 0.0),
            0.0
        );
        assert_eq!(
            grass.loose_ground_force(vec2(0.0, 20.0), 20.0, 0.0, 0.0),
            0.0
        );
    }

    #[test]
    fn mixed_ground_interpolates_ordinary_plowing() {
        let speed = vec2(0.0, 20.0);
        let resistance = |id| {
            // Compare the underlying plowing without the separate grass sidewall effect.
            let surface = Surface {
                grass: false,
                grip_gain: 1.0,
                ..Surface::from_id(id, Tires::DryGravel)
            };
            -surface.loose_ground_force(speed, 20.0, 5000.0, 0.0)
        };
        let expected = (resistance(46) + resistance(21)) * 0.5;
        for id in [38, 48] {
            assert!((resistance(id) - expected).abs() < 0.01);
        }
    }

    #[test]
    fn spinning_tread_reduces_broadside_resistance_on_gravel_and_dirt() {
        for id in [13, 19, 26, 46, 47, 48, 50] {
            let surface = Surface::from_id(id, Tires::DryGravel);
            for direction in [-1.0, 1.0] {
                let speed = vec2(0.0, direction * 12.0);
                let solve = |spin, torque, brake| {
                    let mut wheel = Wheel {
                        spin_rate: spin,
                        ..Wheel::default()
                    };
                    let rotation = WheelRotation::new(spin, true, torque, brake);
                    Patch {
                        surface,
                        load: 6000.0,
                        ..patch(speed)
                    }
                    .solve(&mut wheel, &rotation)
                    .force
                    .y
                };
                let locked = solve(0.0, 0.0, 5000.0);
                assert_eq!(solve(0.0, 700.0, 5000.0), locked);
                for spin in [-40.0, 40.0] {
                    let spinning = solve(spin, 0.0, 0.0);
                    assert!(
                        spinning * direction < 0.0 && spinning.abs() < 0.68 * locked.abs(),
                        "{id}: {locked} / {spinning}"
                    );
                }
            }
            let speed = vec2(4.0, 12.0);
            let ground_force = |tread_speed| {
                surface.loose_ground_force(speed, speed.length(), 6000.0, tread_speed)
            };
            assert_eq!(ground_force(0.0), ground_force(speed.x));
        }
    }

    #[test]
    fn overloaded_loose_surfaces_gain_less_grip_than_the_original_contact() {
        let nominal = tarmac_hard::REFERENCE_LOAD;
        let speed = vec2(9.0, 18.0);
        let force = |surface, load| {
            let mut wheel = Wheel::default();
            let rotation = WheelRotation::new(0.0, true, 0.0, 5000.0);
            Patch {
                surface,
                load,
                ..patch(speed)
            }
            .solve(&mut wheel, &rotation)
            .force
            .abs()
        };
        for id in [13, 19, 21, 22, 26, 32, 38, 46, 47, 48, 50] {
            let surface = Surface::from_id(id, Tires::DryGravel);
            let reference = Surface {
                soil_yield: 0.0,
                ..surface
            };
            assert_eq!(force(surface, nominal), force(reference, nominal));
            let loaded = force(surface, 3.0 * nominal);
            let original = force(reference, 3.0 * nominal);
            assert!(
                loaded.cmpgt(force(surface, nominal)).all(),
                "{id}: {loaded}"
            );
            assert!(
                loaded.cmplt(0.9 * original).all(),
                "{id}: {loaded} / {original}"
            );
        }
        let hard_ground = Surface::from_id(0, Tires::DryTarmac);
        assert_eq!(hard_ground.load_efficiency(3.0 * nominal), 1.0);
    }
}
