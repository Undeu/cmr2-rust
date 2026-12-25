use crate::drive::damage::ShellDeformation;
use crate::drive::{atmosphere::TimeOfDay, effects::Weather, obstacles::CarPose};
use crate::gfx::*;

use super::{CarLightRig, EmitterHealth, LightKind, LightSide, VehicleLightFrameState};
const HEADLIGHT_ON_SUN_DEG: f32 = 8.0;
const HEADLIGHT_OFF_SUN_DEG: f32 = 13.0;
const HEADLIGHT_ON_AMBIENT: f32 = 0.36;
const HEADLIGHT_OFF_AMBIENT: f32 = 0.52;
const HIGH_BEAM_ON_SUN_DEG: f32 = 1.5;
const HIGH_BEAM_OFF_SUN_DEG: f32 = 5.0;
const AUTO_DWELL_SECONDS: f32 = 3.0;


#[derive(Clone, Debug, Default)]
pub(in crate::drive::scene) struct AutoHeadlightController {
    initialized: bool,
    headlights_on: bool,
    high_beam_on: bool,
    headlight_level: f32,
    high_beam_level: f32,
    headlight_dwell_s: f32,
    high_beam_dwell_s: f32,
    last_time_of_day: Option<TimeOfDay>,
    pending_dt: f32,
}

impl AutoHeadlightController {
    pub(in crate::drive::scene) fn reset(&mut self) {
        self.initialized = false;
        self.headlights_on = false;
        self.high_beam_on = false;
        self.headlight_level = 0.0;
        self.high_beam_level = 0.0;
        self.headlight_dwell_s = 0.0;
        self.high_beam_dwell_s = 0.0;
        self.pending_dt = 0.0;
    }

    pub(in crate::drive::scene) fn queue_dt(&mut self, dt: f32) {
        self.pending_dt = (self.pending_dt + dt.clamp(0.0, 0.1)).min(0.25);
    }

    pub(in crate::drive::scene) fn take_dt(&mut self) -> f32 {
        std::mem::take(&mut self.pending_dt)
    }

    pub(in crate::drive::scene) fn is_on(&self) -> bool {
        self.headlights_on || self.headlight_level > 0.01
    }

    pub(in crate::drive::scene) fn update(
        &mut self,
        sun_elevation_deg: f32,
        sky_ambient: Vec3,
        weather: Weather,
        overcast: f32,
        time_of_day: TimeOfDay,
        dt: f32,
    ) -> (f32, f32) {
        let solar_factor = (sun_elevation_deg / 14.0).clamp(0.0, 1.0);
        let weather_darkness = match weather {
            Weather::Clear => 0.0,
            Weather::Cloudy => 0.15,
            Weather::Mist => 0.45,
            Weather::Rain(i) => 0.28 + 0.35 * i.clamp(0.0, 1.0),
            Weather::Snow(i) => 0.22 + 0.30 * i.clamp(0.0, 1.0),
        };
        let sky_luma = sky_ambient.dot(vec3(0.2126, 0.7152, 0.0722));
        let ambient_score =
            (solar_factor * (1.0 - weather_darkness * 0.75) * (1.0 - overcast.clamp(0.0, 1.0) * 0.20))
                .min(sky_luma * 3.8);

        let want_head_on = sun_elevation_deg < HEADLIGHT_ON_SUN_DEG || ambient_score < HEADLIGHT_ON_AMBIENT;
        let want_head_off = sun_elevation_deg > HEADLIGHT_OFF_SUN_DEG && ambient_score > HEADLIGHT_OFF_AMBIENT;

        let preset_changed = self.last_time_of_day != Some(time_of_day);
        if !self.initialized || preset_changed {
            self.initialized = true;
            self.last_time_of_day = Some(time_of_day);
            self.headlights_on = want_head_on;
            self.high_beam_on = self.headlights_on && sun_elevation_deg < HIGH_BEAM_ON_SUN_DEG;
            self.headlight_level = if self.headlights_on { 1.0 } else { 0.0 };
            self.high_beam_level = if self.high_beam_on { 1.0 } else { 0.0 };
            self.headlight_dwell_s = 0.0;
            self.high_beam_dwell_s = 0.0;
            return (self.headlight_level, self.high_beam_level);
        }

        let dt = dt.clamp(0.0, 0.25);
        if !self.headlights_on {
            if want_head_on {
                self.headlight_dwell_s += dt;
                if self.headlight_dwell_s >= AUTO_DWELL_SECONDS {
                    self.headlights_on = true;
                    self.headlight_dwell_s = 0.0;
                }
            } else {
                self.headlight_dwell_s = 0.0;
            }
        } else if want_head_off {
            self.headlight_dwell_s += dt;
            if self.headlight_dwell_s >= AUTO_DWELL_SECONDS {
                self.headlights_on = false;
                self.headlight_dwell_s = 0.0;
            }
        } else {
            self.headlight_dwell_s = 0.0;
        }

        let want_high_on = self.headlights_on && sun_elevation_deg < HIGH_BEAM_ON_SUN_DEG;
        let want_high_off = !self.headlights_on || sun_elevation_deg > HIGH_BEAM_OFF_SUN_DEG;
        if !self.high_beam_on {
            if want_high_on {
                self.high_beam_dwell_s += dt;
                if self.high_beam_dwell_s >= AUTO_DWELL_SECONDS {
                    self.high_beam_on = true;
                    self.high_beam_dwell_s = 0.0;
                }
            } else {
                self.high_beam_dwell_s = 0.0;
            }
        } else if want_high_off {
            self.high_beam_dwell_s += dt;
            if self.high_beam_dwell_s >= AUTO_DWELL_SECONDS {
                self.high_beam_on = false;
                self.high_beam_dwell_s = 0.0;
            }
        } else {
            self.high_beam_dwell_s = 0.0;
        }

        let head_target = if self.headlights_on { 1.0 } else { 0.0 };
        let head_rate = if head_target > self.headlight_level {
            dt / 0.35
        } else {
            dt / 0.45
        };
        if self.headlight_level < head_target {
            self.headlight_level = (self.headlight_level + head_rate).min(head_target);
        } else {
            self.headlight_level = (self.headlight_level - head_rate).max(head_target);
        }

        let high_target = if self.high_beam_on { 1.0 } else { 0.0 };
        let high_rate = if high_target > self.high_beam_level {
            dt / 0.35
        } else {
            dt / 0.45
        };
        if self.high_beam_level < high_target {
            self.high_beam_level = (self.high_beam_level + high_rate).min(high_target);
        } else {
            self.high_beam_level = (self.high_beam_level - high_rate).max(high_target);
        }

        (self.headlight_level, self.high_beam_level)
    }
}

pub(in crate::drive::scene) fn compute_headlight_shadow_vp(
    left_pos: Vec3,
    right_pos: Vec3,
    dir: Vec3,
    up: Vec3,
    range: f32,
) -> Mat4 {
    let forward = dir.normalize_or_zero();
    let up_n = up.normalize_or_zero();
    let origin = (left_pos + right_pos) * 0.5 - forward * 0.35;
    let view = Mat4::look_at_rh(origin, origin + forward * 15.0, up_n);
    let proj = Mat4::perspective_rh(72.0_f32.to_radians(), 1.65, 0.85, range.max(10.0));
    proj * view
}

/// Computes a single dynamic ground-bounce VPL placed ahead of the car where the active
/// headlight beams hit the road surface. Returns `(pos, radius_m, linear_color, strength)`.
#[allow(clippy::too_many_arguments)]
pub(in crate::drive::scene) fn compute_bounce_vpl(
    left_pos: Vec3,
    right_pos: Vec3,
    dir: Vec3,
    left_i: f32,
    right_i: f32,
    high_beam: f32,
    terrain: Option<&crate::drive::terrain::Terrain>,
    wetness: f32,
) -> (Vec3, f32, Vec3, f32) {
    let total_i = left_i.max(0.0) + right_i.max(0.0);
    if total_i <= 0.01 {
        return (Vec3::ZERO, 16.0, Vec3::ZERO, 0.0);
    }
    let w_l = left_i.max(0.0) / total_i;
    let w_r = right_i.max(0.0) / total_i;
    let origin = left_pos * w_l + right_pos * w_r;
    let forward = dir.normalize_or_zero();
    let dist = 8.5 + high_beam.clamp(0.0, 1.0) * 3.5;
    let mut pos = origin + forward * dist;
    if let Some(t) = terrain
        && let Some(g) = t.ground(pos.xz(), origin.y + 4.0)
    {
        pos.y = g.height + 0.72;
    } else {
        pos.y = origin.y + 0.12;
    }
    // Wet tarmac absorbs more diffuse bounce than dry gravel/snow.
    let wet_scale = 1.0 - wetness.clamp(0.0, 1.0) * 0.25;
    let color = vec3(1.0, 0.89, 0.72) * wet_scale;
    // Calibrated subtle fill (~0.10-0.14 per active beam) so tree undersides & banks glow naturally.
    let strength = (total_i * 0.105).clamp(0.0, 0.95);
    let radius = 16.0 + high_beam.clamp(0.0, 1.0) * 5.0;
    (pos, radius, color, strength)
}

/// Computes volumetric fog/precipitation scatter density for headlight cones.
pub(in crate::drive::scene) fn compute_volumetric_scatter(
    weather: Weather,
    overcast: f32,
    mie_density: f32,
) -> f32 {
    let ov = overcast.clamp(0.0, 1.0);
    let raw = match weather {
        Weather::Clear => 0.008 + (mie_density * 5.0).clamp(0.0, 0.010),
        Weather::Cloudy => 0.075 + ov * 0.06 + (mie_density * 25.0).clamp(0.0, 0.08),
        Weather::Mist => 0.62 + (mie_density * 45.0).clamp(0.0, 0.25),
        Weather::Rain(i) => 0.12 + 0.62 * i.clamp(0.0, 1.0) + ov * 0.10,
        Weather::Snow(i) => 0.16 + 0.72 * i.clamp(0.0, 1.0) + ov * 0.10,
    };
    raw.clamp(0.005, 1.15)
}

fn flicker_hash(n: u32, seed: u32) -> f32 {
    let mut x = n.wrapping_mul(0x9e37_79b9) ^ seed.wrapping_mul(0x85eb_ca6b);
    x ^= x >> 16;
    x = x.wrapping_mul(0x85eb_ca6b);
    x ^= x >> 13;
    (x & 0xffff) as f32 / 65535.0
}

/// Stateful per-lamp electrical fault tracker.
/// Light faults flicker strictly on G-force jolts/bumps; moderate-to-severe faults become
/// hypersensitive to shocks and progressively add erratic, longer spontaneous dropouts.
#[derive(Clone, Copy, Debug)]
pub(in crate::drive::scene) struct LampFlickerState {
    drop_remaining_s: f32,
    drop_scale: f32,
    cooldown_s: f32,
    event_counter: u32,
    last_scale: f32,
}

impl Default for LampFlickerState {
    fn default() -> Self {
        Self {
            drop_remaining_s: 0.0,
            drop_scale: 1.0,
            cooldown_s: 0.0,
            event_counter: 1,
            last_scale: 1.0,
        }
    }
}

impl LampFlickerState {
    pub(in crate::drive::scene) fn reset(&mut self) {
        *self = Self::default();
    }

    pub(in crate::drive::scene) fn step(
        &mut self,
        shell: &ShellDeformation,
        local_pos: Vec3,
        electrical_damage: f32,
        jolt_g: f32,
        dt: f32,
        side_seed: u32,
    ) -> EmitterHealth {
        let dent_m = shell.max_dent_near(local_pos, 0.32);
        if dent_m >= 0.16 {
            self.last_scale = 0.0;
            self.drop_remaining_s = 0.0;
            return EmitterHealth {
                scale: 0.0,
                aim_offset: Vec3::ZERO,
            };
        }
        let local_fault = ((dent_m - 0.05) / (0.16 - 0.05)).clamp(0.0, 1.0);
        let elec_fault = ((electrical_damage - 0.12) / 0.88).clamp(0.0, 1.0);
        let fault = 1.0 - (1.0 - local_fault) * (1.0 - elec_fault * 0.92);
        let side_sign = if local_pos.x >= 0.0 { 1.0 } else { -1.0 };
        let aim_offset = vec3(side_sign * local_fault * 0.14, -local_fault * 0.08, 0.0);

        if fault <= 0.001 {
            self.reset();
            return EmitterHealth {
                scale: 1.0,
                aim_offset,
            };
        }

        let dt = dt.clamp(0.0, 0.25);
        if dt <= 1e-5 {
            return EmitterHealth {
                scale: self.last_scale,
                aim_offset,
            };
        }

        if self.drop_remaining_s > 0.0 {
            self.drop_remaining_s = (self.drop_remaining_s - dt).max(0.0);
            if self.drop_remaining_s <= 0.0 {
                self.last_scale = 1.0;
                // Brief recovery before the next spontaneous dropout.
                let r = flicker_hash(self.event_counter, side_seed ^ 0x51);
                let severe_t = ((fault - 0.45) / 0.55).clamp(0.0, 1.0);
                self.cooldown_s = (0.04 + (1.0 - severe_t) * 0.25) * (0.4 + r * 0.9);
            } else {
                // Keep a slight erratic sputter during longer dropouts on severe damage.
                let stutter_r = flicker_hash(
                    self.event_counter.wrapping_add((self.drop_remaining_s * 30.0) as u32),
                    side_seed ^ 0xA7,
                );
                let scale = if fault >= 0.55 && stutter_r > 0.86 {
                    self.drop_scale.max(0.35)
                } else {
                    self.drop_scale
                };
                self.last_scale = scale;
                return EmitterHealth { scale, aim_offset };
            }
        }

        self.cooldown_s = (self.cooldown_s - dt).max(0.0);

        // Shock threshold decreases monotonically with fault severity:
        // mild faults (~0.10): only big bumps/landings (~2.0 G);
        // moderate (~0.45): small bumps/curbs (~0.35 G);
        // severe (~1.0): hypersensitive (~0.18 G).
        let g_threshold = if fault < 0.45 {
            let t = fault / 0.45;
            2.2 + (0.35 - 2.2) * t
        } else {
            let t = (fault - 0.45) / 0.55;
            0.35 + (0.18 - 0.35) * t
        };

        let shock_excess = jolt_g - g_threshold;
        if shock_excess > 0.0 && self.cooldown_s <= 0.06 {
            self.event_counter = self.event_counter.wrapping_add(1);
            let r_dur = flicker_hash(self.event_counter, side_seed ^ 0x13);
            let r_lvl = flicker_hash(self.event_counter, side_seed ^ 0x29);
            let shock_norm = (shock_excess / 2.0).clamp(0.0, 1.0);
            if fault < 0.45 {
                let t = fault / 0.45;
                self.drop_remaining_s = (0.04 + 0.10 * (0.4 * r_dur + 0.6 * shock_norm)).clamp(0.04, 0.14);
                self.drop_scale = (0.55 - 0.40 * (0.5 * t + 0.5 * shock_norm) * (0.65 + 0.35 * r_lvl))
                    .clamp(0.15, 0.55);
            } else {
                let t = (fault - 0.45) / 0.55;
                self.drop_remaining_s = 0.08 + (0.18 + 0.42 * t) * (0.35 + 0.65 * r_dur);
                self.drop_scale = (0.20 * (1.0 - t) * r_lvl).clamp(0.0, 0.20);
            }
            self.last_scale = self.drop_scale;
            return EmitterHealth {
                scale: self.last_scale,
                aim_offset,
            };
        }

        // Spontaneous dropouts only appear once fault >= 0.45, growing more frequent and longer.
        if fault >= 0.45 && self.cooldown_s <= 0.0 {
            let t = (fault - 0.45) / 0.55;
            // Expected rate per second: ~0.45/s at 0.50 up to ~2.8/s near 1.0.
            let rate_hz = 0.25 + 2.6 * t * t;
            let p = (rate_hz * dt).clamp(0.0, 0.95);
            self.event_counter = self.event_counter.wrapping_add(1);
            let r = flicker_hash(self.event_counter, side_seed ^ 0x3D);
            if r < p {
                let r_dur = flicker_hash(self.event_counter, side_seed ^ 0x71);
                let r_lvl = flicker_hash(self.event_counter, side_seed ^ 0x8F);
                let min_d = 0.05 + 0.15 * t;
                let max_d = 0.22 + 0.88 * t * t;
                self.drop_remaining_s = min_d + (max_d - min_d) * r_dur * r_dur.sqrt();
                self.drop_scale = if t > 0.35 && r_lvl < 0.78 {
                    0.0
                } else {
                    0.05 + 0.22 * r_lvl * (1.0 - 0.7 * t)
                };
                self.last_scale = self.drop_scale;
                return EmitterHealth {
                    scale: self.last_scale,
                    aim_offset,
                };
            }
        }

        self.last_scale = 1.0;
        EmitterHealth {
            scale: 1.0,
            aim_offset,
        }
    }
}

