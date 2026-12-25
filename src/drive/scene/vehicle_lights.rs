use std::cmp::Reverse;
use std::collections::{BinaryHeap, HashMap};
use std::path::Path;

use super::car_mesh::{Alpha, Part};
use crate::Result;
use crate::drive::{
    atmosphere::TimeOfDay,
    damage::{ShellDeformation, ShellLayer},
    effects::Weather,
    obstacles::CarPose,
};
use crate::gfx::*;
use crate::{decode, u16_at, u32_at};

const HEADLIGHT_ON_SUN_DEG: f32 = 8.0;
const HEADLIGHT_OFF_SUN_DEG: f32 = 13.0;
const HEADLIGHT_ON_AMBIENT: f32 = 0.36;
const HEADLIGHT_OFF_AMBIENT: f32 = 0.52;
const HIGH_BEAM_ON_SUN_DEG: f32 = 1.5;
const HIGH_BEAM_OFF_SUN_DEG: f32 = 5.0;
const AUTO_DWELL_SECONDS: f32 = 3.0;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum LightKind {
    Headlight,
    RallyPod,
    Taillight,
    Reverse,
    CenterBrake,
    RearFog,
    TurnSignal,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum LightSide {
    Left,
    Right,
}

#[derive(Clone, Copy, Debug)]
pub(super) struct LightEmitter {
    pub local_pos: Vec3,
    pub local_dir: Vec3,
    pub size: f32,
    pub kind: LightKind,
    pub side: LightSide,
}

#[derive(Clone, Debug)]
pub(super) struct CarLightRig {
    pub emitters: Vec<LightEmitter>,
    pub left_beam_pos: Vec3,
    pub right_beam_pos: Vec3,
    pub left_tail_pos: Vec3,
    pub right_tail_pos: Vec3,
    pub reverse_pos: Vec3,
}

#[derive(Clone, Copy, Debug)]
pub(super) struct EmitterHealth {
    pub scale: f32,
    pub aim_offset: Vec3,
}

#[derive(Clone, Copy, Debug)]
pub(super) struct VehicleLightFrameState {
    pub headlight_level: f32,
    pub high_beam_level: f32,
    pub brake: f32,
    pub reversing: bool,
    pub rear_fog_level: f32,
    pub clock_s: f32,
    pub left_health: EmitterHealth,
    pub right_health: EmitterHealth,
    pub taillight_intensity_l: f32,
    pub taillight_intensity_r: f32,
    pub left_tail_health: EmitterHealth,
    pub right_tail_health: EmitterHealth,
}

impl Default for VehicleLightFrameState {
    fn default() -> Self {
        Self {
            headlight_level: 0.0,
            high_beam_level: 0.0,
            brake: 0.0,
            reversing: false,
            rear_fog_level: 0.0,
            clock_s: 0.0,
            left_health: EmitterHealth {
                scale: 1.0,
                aim_offset: Vec3::ZERO,
            },
            right_health: EmitterHealth {
                scale: 1.0,
                aim_offset: Vec3::ZERO,
            },
            taillight_intensity_l: 0.0,
            taillight_intensity_r: 0.0,
            left_tail_health: EmitterHealth {
                scale: 1.0,
                aim_offset: Vec3::ZERO,
            },
            right_tail_health: EmitterHealth {
                scale: 1.0,
                aim_offset: Vec3::ZERO,
            },
        }
    }
}

fn average_pos(points: impl Iterator<Item = Vec3>, fallback: Vec3) -> Vec3 {
    let mut sum = Vec3::ZERO;
    let mut count = 0usize;
    for p in points {
        sum += p;
        count += 1;
    }
    if count > 0 {
        sum / (count as f32)
    } else {
        fallback
    }
}

impl CarLightRig {
    pub(super) fn from_emitters(emitters: Vec<LightEmitter>, center: Vec3, half: Vec3) -> Self {
        let fb_left_head = vec3(center.x + half.x * 0.68, center.y + half.y * 0.05, center.z + half.z * 0.94);
        let fb_right_head = vec3(center.x - half.x * 0.68, center.y + half.y * 0.05, center.z + half.z * 0.94);
        let fb_left_tail = vec3(center.x + half.x * 0.70, center.y + half.y * 0.14, center.z - half.z * 0.94);
        let fb_right_tail = vec3(center.x - half.x * 0.70, center.y + half.y * 0.14, center.z - half.z * 0.94);
        let fb_rev = vec3(center.x, center.y + half.y * 0.10, center.z - half.z * 0.95);

        let left_beam_pos = average_pos(
            emitters
                .iter()
                .filter(|e| e.kind == LightKind::Headlight && e.side == LightSide::Left)
                .map(|e| e.local_pos),
            fb_left_head,
        );
        let right_beam_pos = average_pos(
            emitters
                .iter()
                .filter(|e| e.kind == LightKind::Headlight && e.side == LightSide::Right)
                .map(|e| e.local_pos),
            fb_right_head,
        );
        let left_tail_pos = average_pos(
            emitters
                .iter()
                .filter(|e| e.kind == LightKind::Taillight && e.side == LightSide::Left)
                .map(|e| e.local_pos),
            fb_left_tail,
        );
        let right_tail_pos = average_pos(
            emitters
                .iter()
                .filter(|e| e.kind == LightKind::Taillight && e.side == LightSide::Right)
                .map(|e| e.local_pos),
            fb_right_tail,
        );
        let reverse_pos = average_pos(
            emitters
                .iter()
                .filter(|e| e.kind == LightKind::Reverse)
                .map(|e| e.local_pos),
            fb_rev,
        );
        Self {
            emitters,
            left_beam_pos,
            right_beam_pos,
            left_tail_pos,
            right_tail_pos,
            reverse_pos,
        }
    }

    pub(super) fn from_bounds(center: Vec3, half: Vec3) -> Self {
        let front_z = center.z + half.z * 0.94;
        let rear_z = center.z - half.z * 0.94;
        let head_y = center.y + half.y * 0.05;
        let tail_y = center.y + half.y * 0.14;
        let head_x = half.x * 0.68;
        let tail_x = half.x * 0.70;
        let emitters = vec![
            LightEmitter {
                local_pos: vec3(head_x, head_y, front_z),
                local_dir: Vec3::Z,
                size: 0.18,
                kind: LightKind::Headlight,
                side: LightSide::Left,
            },
            LightEmitter {
                local_pos: vec3(-head_x, head_y, front_z),
                local_dir: Vec3::Z,
                size: 0.18,
                kind: LightKind::Headlight,
                side: LightSide::Right,
            },
            LightEmitter {
                local_pos: vec3(tail_x, tail_y, rear_z),
                local_dir: Vec3::NEG_Z,
                size: 0.16,
                kind: LightKind::Taillight,
                side: LightSide::Left,
            },
            LightEmitter {
                local_pos: vec3(-tail_x, tail_y, rear_z),
                local_dir: Vec3::NEG_Z,
                size: 0.16,
                kind: LightKind::Taillight,
                side: LightSide::Right,
            },
            LightEmitter {
                local_pos: vec3(tail_x * 0.85, tail_y - 0.04, rear_z),
                local_dir: Vec3::NEG_Z,
                size: 0.12,
                kind: LightKind::Reverse,
                side: LightSide::Left,
            },
            LightEmitter {
                local_pos: vec3(-tail_x * 0.85, tail_y - 0.04, rear_z),
                local_dir: Vec3::NEG_Z,
                size: 0.12,
                kind: LightKind::Reverse,
                side: LightSide::Right,
            },
        ];
        Self::from_emitters(emitters, center, half)
    }

    pub(super) fn load(
        game: &Path,
        cin_stem: Option<&str>,
        body_y_offset: f32,
        bounds_center: Vec3,
        bounds_half: Vec3,
    ) -> Self {
        if let Some(stem) = cin_stem {
            let path = game.join(format!("Game/Cars/{stem}.cin"));
            if let Ok(bytes) = decode(&path)
                && let Ok(mut rig) = parse_cin_lights(&bytes, body_y_offset, bounds_center, bounds_half)
                && !rig.emitters.is_empty()
            {
                if stem == "206" {
                    rig.emitters.push(LightEmitter {
                        local_pos: vec3(0.0, 0.55 + body_y_offset, -1.335),
                        local_dir: Vec3::NEG_Z,
                        size: 0.16,
                        kind: LightKind::CenterBrake,
                        side: LightSide::Left,
                    });
                    rig.emitters.push(LightEmitter {
                        local_pos: vec3(0.0, -0.34 + body_y_offset, -1.999),
                        local_dir: Vec3::NEG_Z,
                        size: 0.10,
                        kind: LightKind::RearFog,
                        side: LightSide::Left,
                    });
                }
                return rig;
            }
        }
        Self::from_bounds(bounds_center, bounds_half)
    }
}

pub(super) fn parse_cin_lights(
    cin: &[u8],
    body_y_offset: f32,
    fallback_center: Vec3,
    fallback_half: Vec3,
) -> Result<CarLightRig> {
    let lights_offset = usize::from(u16_at(cin, 0)?);
    let count = u32_at(cin, lights_offset)? as usize;
    let points = cin
        .get(lights_offset + 4..)
        .ok_or("Section de feux CIN tronquée")?;
    if count > points.len() / 40 {
        return Err("Points de feux CIN tronqués".into());
    }

    let mut front_raw = Vec::new();
    let mut emitters = Vec::new();
    for point in points.chunks_exact(40).take(count) {
        let fixed = |offset: usize| -> Result<f32> {
            Ok(u32_at(point, offset)? as i32 as f32 / 65_536.0)
        };
        let p0 = fixed(0)?;
        let p1 = fixed(4)?;
        let p2 = fixed(8)?;
        let d0 = fixed(12)?;
        let d1 = fixed(16)?;
        let d2 = fixed(20)?;
        let size = fixed(24)?.clamp(0.08, 0.32);
        let typ = point[32];

        // CIN coords: p0 = forward (+Z), p1 = up (+Y), -p2 = left (+X).
        let local_pos = vec3(-p2, p1 + body_y_offset, p0);
        let local_dir = vec3(-d2, d1, d0).normalize_or_zero();
        let side = if local_pos.x >= 0.0 {
            LightSide::Left
        } else {
            LightSide::Right
        };
        match typ {
            8 => {
                front_raw.push((local_pos, if local_dir.length_squared() > 0.1 { local_dir } else { Vec3::Z }, size, side));
            }
            0 | 1 | 6 | 7 => {
                emitters.push(LightEmitter {
                    local_pos,
                    local_dir: if local_dir.length_squared() > 0.1 { local_dir } else { Vec3::NEG_Z },
                    size,
                    kind: LightKind::Taillight,
                    side,
                });
            }
            2 | 3 => {
                emitters.push(LightEmitter {
                    local_pos,
                    local_dir: if local_dir.length_squared() > 0.1 { local_dir } else { Vec3::NEG_Z },
                    size,
                    kind: LightKind::Reverse,
                    side,
                });
            }
            4 | 5 if local_pos.z < 0.0 => {
                emitters.push(LightEmitter {
                    local_pos,
                    local_dir: if local_dir.length_squared() > 0.1 { local_dir } else { Vec3::NEG_Z },
                    size,
                    kind: LightKind::TurnSignal,
                    side,
                });
            }
            _ => {}
        }
    }

    // If a car has more than 2 front lamps (e.g. Stratos/Mini rally pods), the outermost
    // pair (largest |x|) are main headlights and inner lamps are auxiliary rally pods.
    if front_raw.len() > 2 {
        let mut by_outer: Vec<usize> = (0..front_raw.len()).collect();
        by_outer.sort_by(|&a, &b| {
            front_raw[b]
                .0
                .x
                .abs()
                .partial_cmp(&front_raw[a].0.x.abs())
                .unwrap_or(std::cmp::Ordering::Equal)
        });
        let main_a = by_outer[0];
        let main_b = by_outer[1];
        for (idx, (local_pos, local_dir, size, side)) in front_raw.into_iter().enumerate() {
            let kind = if idx == main_a || idx == main_b {
                LightKind::Headlight
            } else {
                LightKind::RallyPod
            };
            emitters.push(LightEmitter {
                local_pos,
                local_dir,
                size,
                kind,
                side,
            });
        }
    } else {
        for (local_pos, local_dir, size, side) in front_raw {
            emitters.push(LightEmitter {
                local_pos,
                local_dir,
                size,
                kind: LightKind::Headlight,
                side,
            });
        }
    }

    Ok(CarLightRig::from_emitters(emitters, fallback_center, fallback_half))
}

#[derive(Clone, Debug, Default)]
pub(super) struct AutoHeadlightController {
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
    pub(super) fn reset(&mut self) {
        self.initialized = false;
        self.headlights_on = false;
        self.high_beam_on = false;
        self.headlight_level = 0.0;
        self.high_beam_level = 0.0;
        self.headlight_dwell_s = 0.0;
        self.high_beam_dwell_s = 0.0;
        self.pending_dt = 0.0;
    }

    pub(super) fn queue_dt(&mut self, dt: f32) {
        self.pending_dt = (self.pending_dt + dt.clamp(0.0, 0.1)).min(0.25);
    }

    pub(super) fn take_dt(&mut self) -> f32 {
        std::mem::take(&mut self.pending_dt)
    }

    pub(super) fn is_on(&self) -> bool {
        self.headlights_on || self.headlight_level > 0.01
    }

    pub(super) fn update(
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

pub(super) fn compute_headlight_shadow_vp(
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
pub(super) fn compute_bounce_vpl(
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
pub(super) fn compute_volumetric_scatter(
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
pub(super) struct LampFlickerState {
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
    pub(super) fn reset(&mut self) {
        *self = Self::default();
    }

    pub(super) fn step(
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

fn generate_lens_corona_texture() -> Texture2D {
    let size = 64u16;
    let mut bytes = vec![0u8; usize::from(size) * usize::from(size) * 4];
    let half = (f32::from(size) - 1.0) * 0.5;
    for y in 0..size {
        for x in 0..size {
            let u = (f32::from(x) - half) / half;
            let v = (f32::from(y) - half) / half;
            let r = (u * u + v * v).sqrt();
            let core = (-r * r * 14.0).exp();
            let ring = (-(r - 0.30) * (r - 0.30) * 42.0).exp() * 0.22;
            let halo = (-r * r * 3.8).exp() * 0.48;
            let edge_fade = (1.0 - (r - 0.72) / 0.28).clamp(0.0, 1.0);
            let intensity = ((core + ring + halo) * edge_fade).clamp(0.0, 1.0);
            let idx = (usize::from(y) * usize::from(size) + usize::from(x)) * 4;
            let c = (intensity * 255.0).round() as u8;
            bytes[idx] = c;
            bytes[idx + 1] = c;
            bytes[idx + 2] = c;
            bytes[idx + 3] = c;
        }
    }
    Texture2D::from_rgba8(size, size, &bytes)
}

pub(super) struct HeadlightOpticMesh {
    emitter_index: usize,
    local_positions: Vec<Vec3>,
    local_normals: Vec<Vec3>,
    shell_nodes: Vec<usize>,
    mesh: Mesh,
}

fn closest_point_on_triangle(p: Vec3, a: Vec3, b: Vec3, c: Vec3) -> (Vec3, Vec3) {
    let ab = b - a;
    let ac = c - a;
    let ap = p - a;
    let d1 = ab.dot(ap);
    let d2 = ac.dot(ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return (a, vec3(1.0, 0.0, 0.0));
    }

    let bp = p - b;
    let d3 = ab.dot(bp);
    let d4 = ac.dot(bp);
    if d3 >= 0.0 && d4 <= d3 {
        return (b, vec3(0.0, 1.0, 0.0));
    }

    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        return (a + ab * v, vec3(1.0 - v, v, 0.0));
    }

    let cp = p - c;
    let d5 = ab.dot(cp);
    let d6 = ac.dot(cp);
    if d6 >= 0.0 && d5 <= d6 {
        return (c, vec3(0.0, 0.0, 1.0));
    }

    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        return (a + ac * w, vec3(1.0 - w, 0.0, w));
    }

    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return (b + (c - b) * w, vec3(0.0, 1.0 - w, w));
    }

    let denom = 1.0 / (va + vb + vc);
    let v = vb * denom;
    let w = vc * denom;
    let u = 1.0 - v - w;
    (a + ab * v + ac * w, vec3(u, v, w))
}

#[inline]
fn rgb_luma(rgb: [f32; 3]) -> f32 {
    0.2126 * rgb[0] + 0.7152 * rgb[1] + 0.0722 * rgb[2]
}

#[inline]
fn rgb_saturation(rgb: [f32; 3]) -> f32 {
    let hi = rgb[0].max(rgb[1]).max(rgb[2]);
    let lo = rgb[0].min(rgb[1]).min(rgb[2]);
    if hi <= 1e-4 {
        0.0
    } else {
        (hi - lo) / hi
    }
}

#[inline]
fn color_dist(a: [f32; 3], b: [f32; 3]) -> f32 {
    let dr = a[0] - b[0];
    let dg = a[1] - b[1];
    let db = a[2] - b[2];
    (dr * dr + dg * dg + db * db).sqrt()
}

#[inline]
fn pure_redness(rgb: [f32; 3]) -> f32 {
    (rgb[0] - rgb[1] * 1.15 - rgb[2] * 0.35).max(0.0)
}

#[inline]
fn smoothstep_f32(edge0: f32, edge1: f32, x: f32) -> f32 {
    let t = ((x - edge0) / (edge1 - edge0)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

#[inline]
fn image_pixel_rgb(img: &Image, x: usize, y: usize) -> [f32; 3] {
    let idx = (y * usize::from(img.width) + x) * 4;
    [
        f32::from(img.bytes[idx]) / 255.0,
        f32::from(img.bytes[idx + 1]) / 255.0,
        f32::from(img.bytes[idx + 2]) / 255.0,
    ]
}

struct OpticField {
    intensity: Vec<f32>,
}

fn compute_optic_field(
    img: &Image,
    seed_uv: Vec2,
    px_per_m: f32,
    emitter_size: f32,
    kind: LightKind,
    siblings: &[(f32, f32)],
) -> Option<OpticField> {
    let w = usize::from(img.width);
    let h = usize::from(img.height);
    if w == 0 || h == 0 || img.bytes.len() < w * h * 4 {
        return None;
    }

    let u = seed_uv.x.rem_euclid(1.0);
    let v = seed_uv.y.rem_euclid(1.0);
    let sx = ((u * w as f32).floor() as i32).clamp(0, w as i32 - 1);
    let sy = ((v * h as f32).floor() as i32).clamp(0, h as i32 - 1);

    let is_red_lamp = matches!(
        kind,
        LightKind::Taillight | LightKind::CenterBrake | LightKind::RearFog
    );
    let r_seed = (0.045 * px_per_m).clamp(2.0, 10.0) as i32;
    let mut best_x = sx;
    let mut best_y = sy;
    let mut best_score = f32::NEG_INFINITY;
    let mut best_neutral_luma = 0.0_f32;
    for dy in -r_seed..=r_seed {
        let ny = sy + dy;
        if ny < 0 || ny >= h as i32 {
            continue;
        }
        for dx in -r_seed..=r_seed {
            let nx = sx + dx;
            if nx < 0 || nx >= w as i32 {
                continue;
            }
            let dist_px = ((dx * dx + dy * dy) as f32).sqrt();
            if dist_px > r_seed as f32 {
                continue;
            }
            let rgb = image_pixel_rgb(img, nx as usize, ny as usize);
            let luma = rgb_luma(rgb);
            let score = if is_red_lamp {
                let red = pure_redness(rgb);
                rgb[0] * (0.40 + 0.60 * smoothstep_f32(0.04, 0.25, red))
                    - 0.12 * (dist_px / r_seed.max(1) as f32)
            } else {
                let sat = rgb_saturation(rgb);
                if luma > best_neutral_luma && sat < 0.35 {
                    best_neutral_luma = luma;
                }
                luma * (1.0 - 0.55 * sat) - 0.15 * (dist_px / r_seed.max(1) as f32)
            };
            if score > best_score {
                best_score = score;
                best_x = nx;
                best_y = ny;
            }
        }
    }

    // For red-tinted reverse lenses (e.g. Peugeot 206 Phase 1), allow red seed fallback
    // when no clear/white pixel exists near the emitter.
    if kind == LightKind::Reverse && best_neutral_luma < 0.18 {
        let mut best_red_score = f32::NEG_INFINITY;
        for dy in -r_seed..=r_seed {
            let ny = sy + dy;
            if ny < 0 || ny >= h as i32 {
                continue;
            }
            for dx in -r_seed..=r_seed {
                let nx = sx + dx;
                if nx < 0 || nx >= w as i32 {
                    continue;
                }
                let dist_px = ((dx * dx + dy * dy) as f32).sqrt();
                if dist_px > r_seed as f32 {
                    continue;
                }
                let rgb = image_pixel_rgb(img, nx as usize, ny as usize);
                let luma = rgb_luma(rgb);
                let score = rgb[0].max(luma) - 0.12 * (dist_px / r_seed.max(1) as f32);
                if score > best_red_score {
                    best_red_score = score;
                    best_x = nx;
                    best_y = ny;
                }
            }
        }
    }

    let seed_rgb = image_pixel_rgb(img, best_x as usize, best_y as usize);
    let seed_luma = rgb_luma(seed_rgb);
    let seed_redness = pure_redness(seed_rgb);
    let red_tinted_reverse = kind == LightKind::Reverse && seed_redness > 0.08;
    let seed_bright = if is_red_lamp || red_tinted_reverse {
        seed_rgb[0].max(seed_luma)
    } else {
        seed_luma
    };
    if seed_bright < 0.12 {
        return None;
    }

    let (rx_m, ry_m) = match kind {
        LightKind::Headlight => (
            (emitter_size * 1.15).clamp(0.12, 0.21),
            (emitter_size * 0.78).clamp(0.08, 0.15),
        ),
        LightKind::RallyPod => {
            let r = (emitter_size * 0.90).clamp(0.08, 0.14);
            (r, r)
        }
        LightKind::Taillight => (
            (emitter_size * 1.15).clamp(0.11, 0.20),
            (emitter_size * 0.52).clamp(0.05, 0.095),
        ),
        LightKind::CenterBrake => (
            (emitter_size * 1.15).clamp(0.12, 0.22),
            (emitter_size * 0.22).clamp(0.025, 0.045),
        ),
        LightKind::RearFog => (
            (emitter_size * 0.75).clamp(0.055, 0.095),
            (emitter_size * 0.45).clamp(0.032, 0.055),
        ),
        LightKind::Reverse => (
            (emitter_size * 0.62).clamp(0.05, 0.09),
            (emitter_size * 0.52).clamp(0.04, 0.075),
        ),
        LightKind::TurnSignal => return None,
    };
    let max_px = (w.max(h) as f32) * 0.28;
    let lim_x = (rx_m * px_per_m).clamp(6.0, max_px);
    let lim_y = (ry_m * px_per_m).clamp(6.0, max_px);

    let pad_x = (lim_x * 1.15).ceil() as i32;
    let pad_y = (lim_y * 1.15).ceil() as i32;
    let bx0 = (best_x - pad_x).clamp(0, w as i32 - 1) as usize;
    let bx1 = (best_x + pad_x).clamp(0, w as i32 - 1) as usize;
    let by0 = (best_y - pad_y).clamp(0, h as i32 - 1) as usize;
    let by1 = (best_y + pad_y).clamp(0, h as i32 - 1) as usize;
    let lw = bx1 - bx0 + 1;
    let lh = by1 - by0 + 1;

    // Continuous geodesic light-reach propagation (Dijkstra) inside local bounding box.
    const INF_COST: f32 = 1e9;
    const MAX_COST: f32 = 3.5;
    let mut dist = vec![INF_COST; lw * lh];
    let mut heap: BinaryHeap<Reverse<(u32, usize, usize)>> = BinaryHeap::new();
    let sx_l = (best_x as usize) - bx0;
    let sy_l = (best_y as usize) - by0;
    dist[sy_l * lw + sx_l] = 0.0;
    heap.push(Reverse((0.0_f32.to_bits(), sx_l, sy_l)));

    let base_step = 0.22 / lim_x.max(lim_y).max(4.0);
    while let Some(Reverse((cost_bits, cx, cy))) = heap.pop() {
        let cur_cost = f32::from_bits(cost_bits);
        let cidx = cy * lw + cx;
        if cur_cost > dist[cidx] || cur_cost > MAX_COST {
            continue;
        }
        let cur_rgb = image_pixel_rgb(img, bx0 + cx, by0 + cy);
        for (ox, oy) in [(-1i32, 0i32), (1, 0), (0, -1), (0, 1)] {
            let nx_i = cx as i32 + ox;
            let ny_i = cy as i32 + oy;
            if nx_i < 0 || nx_i >= lw as i32 || ny_i < 0 || ny_i >= lh as i32 {
                continue;
            }
            let nx = nx_i as usize;
            let ny = ny_i as usize;
            let nxt_rgb = image_pixel_rgb(img, bx0 + nx, by0 + ny);
            let nxt_luma = rgb_luma(nxt_rgb);
            let nxt_sat = rgb_saturation(nxt_rgb);
            let cur_red = pure_redness(cur_rgb);
            let nxt_red = pure_redness(nxt_rgb);
            let nxt_bright = if is_red_lamp || red_tinted_reverse {
                nxt_rgb[0].max(nxt_luma)
            } else {
                nxt_luma
            };
            let dark_barrier = if is_red_lamp || red_tinted_reverse {
                // Dark red horizontal ribs inside taillights stay permeable while black bezels/paint block light.
                (1.0 - smoothstep_f32(0.06, 0.24, nxt_bright))
                    * (1.0 - smoothstep_f32(0.05, 0.16, nxt_red))
                    * 0.55
            } else if kind == LightKind::Reverse {
                (1.0 - smoothstep_f32(0.08, 0.30, nxt_bright)) * 0.55
            } else {
                (1.0 - smoothstep_f32(0.04, 0.20, nxt_bright)) * 0.26
            };
            let edge_barrier = if (is_red_lamp || red_tinted_reverse) && cur_red > 0.06 && nxt_red > 0.06 {
                0.0
            } else if matches!(kind, LightKind::Headlight | LightKind::RallyPod) {
                smoothstep_f32(0.22, 0.60, color_dist(cur_rgb, nxt_rgb)) * 0.24
            } else {
                smoothstep_f32(0.10, 0.42, color_dist(cur_rgb, nxt_rgb)) * 0.48
            };
            let compartment_pen = if is_red_lamp && seed_redness > 0.08 {
                (1.0 - smoothstep_f32(0.04, 0.20, nxt_red)) * 0.55
            } else if !red_tinted_reverse
                && matches!(kind, LightKind::Headlight | LightKind::RallyPod | LightKind::Reverse)
            {
                smoothstep_f32(0.22, 0.54, nxt_sat)
                    * (1.0 - smoothstep_f32(0.68, 0.92, nxt_luma))
                    * 0.38
            } else {
                0.0
            };
            let next_cost = cur_cost + base_step + dark_barrier + edge_barrier + compartment_pen;
            if next_cost <= MAX_COST {
                let nidx = ny * lw + nx;
                if next_cost < dist[nidx] {
                    dist[nidx] = next_cost;
                    heap.push(Reverse((next_cost.to_bits(), nx, ny)));
                }
            }
        }
    }

    let mut reach: Vec<f32> = dist
        .into_iter()
        .map(|c| if c >= INF_COST * 0.5 { 0.0 } else { (-c * 1.15).exp() })
        .collect();
    let mut tmp = vec![0.0_f32; lw * lh];

    // 2-pass separable [0.25, 0.5, 0.25] blur for silky progressive falloff.
    for _ in 0..2 {
        for y in 0..lh {
            let row = y * lw;
            for x in 0..lw {
                let xl = x.saturating_sub(1);
                let xr = (x + 1).min(lw - 1);
                tmp[row + x] = 0.25 * reach[row + xl] + 0.5 * reach[row + x] + 0.25 * reach[row + xr];
            }
        }
        for y in 0..lh {
            let yu = y.saturating_sub(1);
            let yd = (y + 1).min(lh - 1);
            for x in 0..lw {
                reach[y * lw + x] = 0.25 * tmp[yu * lw + x] + 0.5 * tmp[y * lw + x] + 0.25 * tmp[yd * lw + x];
            }
        }
    }

    let mut intensity = vec![0.0_f32; w * h];
    let best_x_f = best_x as f32;
    let best_y_f = best_y as f32;
    for ly in 0..lh {
        let gy = by0 + ly;
        let dy = (gy as f32 - best_y_f) / lim_y;
        for lx in 0..lw {
            let gx = bx0 + lx;
            let dx = (gx as f32 - best_x_f) / lim_x;
            let r_env = (dx * dx + dy * dy).sqrt();
            let spatial = 1.0 - smoothstep_f32(0.30, 1.05, r_env);
            let light_reach = reach[ly * lw + lx];
            if light_reach <= 0.001 && spatial <= 0.001 {
                continue;
            }
            let rgb = image_pixel_rgb(img, gx, gy);
            let luma = rgb_luma(rgb);
            let sat = rgb_saturation(rgb);
            let (tex_w, detail_bright) = if is_red_lamp || red_tinted_reverse {
                // Normalize by seed brightness so darker red taillights (e.g. 206 right) glow evenly.
                let rel_r = (rgb[0] / seed_bright.max(0.28)).clamp(0.0, 1.2);
                let luma_w = smoothstep_f32(0.10, 0.65, rel_r);
                let sim_w = 1.0 - smoothstep_f32(0.18, 0.58, color_dist(rgb, seed_rgb));
                let red_factor = if is_red_lamp && seed_redness > 0.08 {
                    0.20 + 0.80 * smoothstep_f32(0.04, 0.24, pure_redness(rgb))
                } else {
                    1.0
                };
                (
                    luma_w * (0.35 + 0.65 * sim_w) * red_factor,
                    rel_r.clamp(0.0, 1.0),
                )
            } else if matches!(kind, LightKind::Headlight | LightKind::RallyPod) {
                let luma_w = smoothstep_f32(0.05, 0.38, luma);
                let neutral_w = 1.0
                    - smoothstep_f32(0.22, 0.58, sat) * (1.0 - smoothstep_f32(0.70, 0.92, luma));
                let sim_w = 1.0 - smoothstep_f32(0.18, 0.58, color_dist(rgb, seed_rgb));
                (luma_w * neutral_w * (0.55 + 0.45 * sim_w), luma)
            } else {
                let luma_w = smoothstep_f32(0.06, 0.55, luma);
                let neutral_w = 1.0
                    - smoothstep_f32(0.22, 0.58, sat) * (1.0 - smoothstep_f32(0.70, 0.92, luma));
                let sim_w = 1.0 - smoothstep_f32(0.18, 0.58, color_dist(rgb, seed_rgb));
                (luma_w * neutral_w * (0.35 + 0.65 * sim_w), luma)
            };
            let mut part_mask = 1.0_f32;
            if kind == LightKind::Taillight {
                if let Some(upper_y) = siblings
                    .iter()
                    .filter(|&&(sx, sy)| (sx - best_x_f).abs() < lim_x * 1.15 && sy < best_y_f - 3.0)
                    .map(|&(_, sy)| sy)
                    .reduce(f32::max)
                {
                    let y_split = 0.5 * (best_y_f + upper_y);
                    part_mask = smoothstep_f32(y_split - 4.0, y_split + 4.0, gy as f32);
                }
            } else if kind == LightKind::Reverse {
                for &(sib_x, sib_y) in siblings {
                    let vx = sib_x - best_x_f;
                    let vy = sib_y - best_y_f;
                    let len_sq = vx * vx + vy * vy;
                    if len_sq > 1.0 {
                        let t = ((gx as f32 - best_x_f) * vx + (gy as f32 - best_y_f) * vy) / len_sq;
                        part_mask *= 1.0 - smoothstep_f32(0.35, 0.65, t);
                    }
                }
            }
            let reflector_floor = if matches!(kind, LightKind::Headlight | LightKind::RallyPod) {
                0.64 + 0.36 * tex_w
            } else {
                0.28 + 0.72 * tex_w
            };
            let reflector = light_reach * spatial * reflector_floor * part_mask;
            let bulb_core = 0.60 * (-r_env * r_env * 3.6).exp() * light_reach * part_mask;
            let reflector_weight = if matches!(kind, LightKind::Headlight | LightKind::RallyPod) {
                0.82
            } else {
                0.75
            };
            let detail_mod = if matches!(kind, LightKind::Headlight | LightKind::RallyPod) {
                0.72 + 0.28 * detail_bright
            } else {
                0.45 + 0.55 * detail_bright
            };
            let val = ((reflector * reflector_weight + bulb_core) * detail_mod).clamp(0.0, 1.0);
            intensity[gy * w + gx] = val;
        }
    }

    Some(OpticField { intensity })
}

struct SelectedTri {
    part_idx: usize,
    indices: [usize; 3],
    bary: Vec3,
    dist: f32,
    face_normal: Vec3,
}

fn collect_emitter_tris(
    emitter: &LightEmitter,
    parts: &[Part],
    alpha_filter: Alpha,
) -> Vec<SelectedTri> {
    let max_d = (emitter.size * 1.9).clamp(0.24, 0.42);
    let mut selected = Vec::new();
    for (part_idx, part) in parts.iter().enumerate() {
        if part.mount.wheel.is_some()
            || part.layer != ShellLayer::Exterior
            || part.texture_name.is_empty()
            || part.alpha != alpha_filter
        {
            continue;
        }
        for tri in part.mesh.indices.chunks_exact(3) {
            let i0 = usize::from(tri[0]);
            let i1 = usize::from(tri[1]);
            let i2 = usize::from(tri[2]);
            let p0 = part.rest_positions[i0];
            let p1 = part.rest_positions[i1];
            let p2 = part.rest_positions[i2];
            let fn_dir = (p1 - p0).cross(p2 - p0).normalize_or_zero();
            if fn_dir.dot(emitter.local_dir) <= 0.20 {
                continue;
            }
            let (closest, bary) = closest_point_on_triangle(emitter.local_pos, p0, p1, p2);
            let delta = closest - emitter.local_pos;
            if delta.dot(emitter.local_dir).abs() >= 0.24 {
                continue;
            }
            let dist = delta.length();
            if dist < max_d {
                selected.push(SelectedTri {
                    part_idx,
                    indices: [i0, i1, i2],
                    bary,
                    dist,
                    face_normal: fn_dir,
                });
            }
        }
    }
    selected
}

fn build_headlight_optics(
    emitters: &[LightEmitter],
    parts: &[Part],
    texture_images: &HashMap<String, Image>,
) -> (Vec<HeadlightOpticMesh>, Vec<bool>) {
    struct EmitterSeed {
        tris: Vec<SelectedTri>,
        tex_name: String,
        seed_uv: Vec2,
        px_per_m: f32,
        w: usize,
        h: usize,
    }

    let mut seeds: Vec<Option<EmitterSeed>> = Vec::with_capacity(emitters.len());
    for emitter in emitters {
        let mut tris = collect_emitter_tris(emitter, parts, Alpha::Opaque);
        if tris.is_empty() {
            tris = collect_emitter_tris(emitter, parts, Alpha::Glass);
        }
        if tris.is_empty() {
            seeds.push(None);
            continue;
        }
        let seed_tri = tris
            .iter()
            .min_by(|a, b| a.dist.total_cmp(&b.dist))
            .unwrap();
        let seed_part = &parts[seed_tri.part_idx];
        let tex_name = seed_part.texture_name.clone();
        let Some(img) = texture_images.get(&tex_name) else {
            seeds.push(None);
            continue;
        };
        let w = usize::from(img.width);
        let h = usize::from(img.height);
        if w == 0 || h == 0 {
            seeds.push(None);
            continue;
        }
        let [s0, s1, s2] = seed_tri.indices;
        let uv0 = seed_part.local[s0].uv;
        let uv1 = seed_part.local[s1].uv;
        let uv2 = seed_part.local[s2].uv;
        let seed_uv = uv0 * seed_tri.bary.x + uv1 * seed_tri.bary.y + uv2 * seed_tri.bary.z;

        let p0 = seed_part.rest_positions[s0];
        let p1 = seed_part.rest_positions[s1];
        let p2 = seed_part.rest_positions[s2];
        let mut scale_sum = 0.0_f32;
        let mut scale_n = 0.0_f32;
        for (pa, pb, ua, ub) in [(p0, p1, uv0, uv1), (p1, p2, uv1, uv2), (p2, p0, uv2, uv0)] {
            let world_len = (pb - pa).length();
            let px_len = (((ub.x - ua.x) * w as f32).powi(2) + ((ub.y - ua.y) * h as f32).powi(2)).sqrt();
            if world_len > 1e-4 && px_len > 0.5 {
                scale_sum += px_len / world_len;
                scale_n += 1.0;
            }
        }
        let px_per_m = if scale_n > 0.0 {
            (scale_sum / scale_n).clamp(32.0, 2048.0)
        } else {
            160.0
        };
        seeds.push(Some(EmitterSeed {
            tris,
            tex_name,
            seed_uv,
            px_per_m,
            w,
            h,
        }));
    }

    let mut optics = Vec::new();
    let mut has_optic = vec![false; emitters.len()];

    for (emitter_index, emitter) in emitters.iter().enumerate() {
        if emitter.kind == LightKind::TurnSignal {
            continue;
        }
        let Some(seed) = seeds[emitter_index].as_ref() else {
            continue;
        };
        let seed_tex_name = seed.tex_name.clone();
        let seed_uv = seed.seed_uv;
        let px_per_m = seed.px_per_m;
        let w = seed.w;
        let h = seed.h;
        let Some(img) = texture_images.get(&seed_tex_name) else {
            continue;
        };

        let mut siblings = Vec::new();
        if matches!(emitter.kind, LightKind::Taillight | LightKind::Reverse) {
            for (other_idx, other) in emitters.iter().enumerate() {
                if other_idx == emitter_index
                    || other.kind == emitter.kind
                    || !matches!(
                        other.kind,
                        LightKind::Taillight | LightKind::Reverse | LightKind::TurnSignal
                    )
                {
                    continue;
                }
                if let Some(other_seed) = seeds[other_idx].as_ref()
                    && other_seed.tex_name == seed_tex_name
                    && (other_seed.seed_uv.x - seed_uv.x).abs() <= 0.14
                    && (other_seed.seed_uv.y - seed_uv.y).abs() <= 0.14
                {
                    let u = other_seed.seed_uv.x.rem_euclid(1.0);
                    let v = other_seed.seed_uv.y.rem_euclid(1.0);
                    siblings.push((u * w as f32, v * h as f32));
                }
            }
        }

        let Some(optic_field) =
            compute_optic_field(img, seed_uv, px_per_m, emitter.size, emitter.kind, &siblings)
        else {
            continue;
        };

        let tris: Vec<&SelectedTri> = seed
            .tris
            .iter()
            .filter(|t| {
                let part = &parts[t.part_idx];
                if part.texture_name != seed_tex_name {
                    return false;
                }
                let near_seed = t.indices.iter().any(|&vi| {
                    let uv = part.local[vi].uv;
                    (uv.x - seed_uv.x).abs() <= 0.24 && (uv.y - seed_uv.y).abs() <= 0.24
                });
                if near_seed {
                    return true;
                }
                let u0 = t.indices.iter().map(|&vi| part.local[vi].uv.x).fold(f32::INFINITY, f32::min);
                let u1 = t.indices.iter().map(|&vi| part.local[vi].uv.x).fold(f32::NEG_INFINITY, f32::max);
                let v0 = t.indices.iter().map(|&vi| part.local[vi].uv.y).fold(f32::INFINITY, f32::min);
                let v1 = t.indices.iter().map(|&vi| part.local[vi].uv.y).fold(f32::NEG_INFINITY, f32::max);
                let tx0 = ((u0 * w as f32).floor() as i32).clamp(0, w as i32 - 1) as usize;
                let tx1 = ((u1 * w as f32).ceil() as i32).clamp(0, w as i32 - 1) as usize;
                let ty0 = ((v0 * h as f32).floor() as i32).clamp(0, h as i32 - 1) as usize;
                let ty1 = ((v1 * h as f32).ceil() as i32).clamp(0, h as i32 - 1) as usize;
                (ty0..=ty1).any(|y| (tx0..=tx1).any(|x| optic_field.intensity[y * w + x] > 0.01))
            })
            .collect();
        if tris.is_empty() {
            continue;
        }

        let mut u_min = f32::INFINITY;
        let mut u_max = f32::NEG_INFINITY;
        let mut v_min = f32::INFINITY;
        let mut v_max = f32::NEG_INFINITY;
        for t in &tris {
            let part = &parts[t.part_idx];
            for &vi in &t.indices {
                let uv = part.local[vi].uv;
                u_min = u_min.min(uv.x);
                u_max = u_max.max(uv.x);
                v_min = v_min.min(uv.y);
                v_max = v_max.max(uv.y);
            }
        }

        let use_crop = u_min >= 0.0 && u_max <= 1.0 && v_min >= 0.0 && v_max <= 1.0;
        let (x0, x1, y0, y1) = if use_crop {
            let mut x0 = ((u_min * w as f32).floor() as i32 - 1).clamp(0, w as i32 - 1) as usize;
            let mut x1 = ((u_max * w as f32).ceil() as i32 + 1).clamp(0, w as i32 - 1) as usize;
            let mut y0 = ((v_min * h as f32).floor() as i32 - 1).clamp(0, h as i32 - 1) as usize;
            let mut y1 = ((v_max * h as f32).ceil() as i32 + 1).clamp(0, h as i32 - 1) as usize;
            if x1 + 1 < x0 + 4 {
                x1 = (x0 + 3).min(w - 1);
                if x1 + 1 < x0 + 4 {
                    x0 = x1.saturating_sub(3);
                }
            }
            if y1 + 1 < y0 + 4 {
                y1 = (y0 + 3).min(h - 1);
                if y1 + 1 < y0 + 4 {
                    y0 = y1.saturating_sub(3);
                }
            }
            (x0, x1, y0, y1)
        } else {
            (0, w - 1, 0, h - 1)
        };

        let crop_w = x1 - x0 + 1;
        let crop_h = y1 - y0 + 1;
        let mut bytes = vec![0u8; crop_w * crop_h * 4];
        for cy in 0..crop_h {
            let sy = y0 + cy;
            for cx in 0..crop_w {
                let sx = x0 + cx;
                let intensity = optic_field.intensity[sy * w + sx];
                if intensity <= 0.001 {
                    continue;
                }
                let s = intensity.clamp(0.0, 1.0).sqrt();
                let c = (s * 255.0).round() as u8;
                let out_idx = (cy * crop_w + cx) * 4;
                bytes[out_idx] = c;
                bytes[out_idx + 1] = c;
                bytes[out_idx + 2] = c;
                bytes[out_idx + 3] = c;
            }
        }

        let texture = Texture2D::from_rgba8(crop_w as u16, crop_h as u16, &bytes);
        texture.set_filter(FilterMode::Linear);

        let mut local_positions = Vec::with_capacity(tris.len() * 3);
        let mut local_normals = Vec::with_capacity(tris.len() * 3);
        let mut shell_nodes = Vec::with_capacity(tris.len() * 3);
        let mut vertices = Vec::with_capacity(tris.len() * 3);
        let mut indices = Vec::with_capacity(tris.len() * 3);

        let crop_w_f = crop_w as f32;
        let crop_h_f = crop_h as f32;
        let x0_f = x0 as f32;
        let y0_f = y0 as f32;
        let w_f = w as f32;
        let h_f = h as f32;

        for t in &tris {
            let part = &parts[t.part_idx];
            for &vi in &t.indices {
                let pos = part.rest_positions[vi];
                let norm = part
                    .rest_normals
                    .get(vi)
                    .copied()
                    .filter(|n| n.length_squared() > 1e-4)
                    .unwrap_or(t.face_normal)
                    .normalize_or_zero();
                let node = part.shell_nodes.get(vi).copied().unwrap_or(0);
                let raw_uv = part.local[vi].uv;
                let uv = if use_crop {
                    vec2(
                        (raw_uv.x * w_f - x0_f) / crop_w_f,
                        (raw_uv.y * h_f - y0_f) / crop_h_f,
                    )
                } else {
                    raw_uv
                };
                let out_i = vertices.len() as u16;
                local_positions.push(pos);
                local_normals.push(norm);
                shell_nodes.push(node);
                vertices.push(Vertex::new2(pos, uv, WHITE));
                indices.push(out_i);
            }
        }

        has_optic[emitter_index] = true;
        optics.push(HeadlightOpticMesh {
            emitter_index,
            local_positions,
            local_normals,
            shell_nodes,
            mesh: Mesh {
                vertices,
                indices,
                texture: Some(texture),
            },
        });
    }

    (optics, has_optic)
}

pub(super) struct CarLightsVisuals {
    pub rig: CarLightRig,
    corona: Texture2D,
    additive: Material,
    quad: Mesh,
    optics: Vec<HeadlightOpticMesh>,
    emitter_has_optic: Vec<bool>,
    pub last_state: VehicleLightFrameState,
    pub left_beam_flicker: LampFlickerState,
    pub right_beam_flicker: LampFlickerState,
    pub left_tail_flicker: LampFlickerState,
    pub right_tail_flicker: LampFlickerState,
    emitter_flicker: Vec<LampFlickerState>,
    emitter_scale: Vec<f32>,
}

impl CarLightsVisuals {
    pub(super) fn new(
        rig: CarLightRig,
        parts: &[Part],
        texture_images: &HashMap<String, Image>,
    ) -> Self {
        let corona = generate_lens_corona_texture();
        let additive = Material::scene_additive();
        additive.set_alpha_mode(crate::drive::scene::Alpha::Emissive as i32 as f32);
        let quad = Mesh {
            vertices: vec![Vertex::new2(Vec3::ZERO, Vec2::ZERO, WHITE); 4],
            indices: vec![0, 1, 2, 0, 2, 3],
            texture: Some(corona.clone()),
        };
        let (optics, emitter_has_optic) =
            build_headlight_optics(&rig.emitters, parts, texture_images);
        let n = rig.emitters.len();
        Self {
            rig,
            corona,
            additive,
            quad,
            optics,
            emitter_has_optic,
            last_state: VehicleLightFrameState::default(),
            left_beam_flicker: LampFlickerState::default(),
            right_beam_flicker: LampFlickerState::default(),
            left_tail_flicker: LampFlickerState::default(),
            right_tail_flicker: LampFlickerState::default(),
            emitter_flicker: vec![LampFlickerState::default(); n],
            emitter_scale: vec![1.0; n],
        }
    }

    pub(super) fn reset_flicker(&mut self) {
        self.left_beam_flicker.reset();
        self.right_beam_flicker.reset();
        self.left_tail_flicker.reset();
        self.right_tail_flicker.reset();
        for f in &mut self.emitter_flicker {
            f.reset();
        }
        self.emitter_scale.fill(1.0);
    }

    pub(super) fn step_emitter_flickers(
        &mut self,
        shell: &ShellDeformation,
        electrical_damage: f32,
        jolt_g: f32,
        dt: f32,
    ) {
        for (idx, emitter) in self.rig.emitters.iter().enumerate() {
            let seed = match emitter.kind {
                LightKind::Headlight => match emitter.side {
                    LightSide::Left => 0x11,
                    LightSide::Right => 0x22,
                },
                LightKind::RallyPod => 0x300 + idx as u32,
                LightKind::Taillight => match emitter.side {
                    LightSide::Left => 0x33,
                    LightSide::Right => 0x44,
                },
                LightKind::Reverse => 0x900 + idx as u32,
                LightKind::CenterBrake => 0x500 + idx as u32,
                LightKind::RearFog => 0x600 + idx as u32,
                LightKind::TurnSignal => continue,
            };
            self.emitter_scale[idx] = self.emitter_flicker[idx]
                .step(shell, emitter.local_pos, electrical_damage, jolt_g, dt, seed)
                .scale;
        }
    }

    pub(super) fn draw(&mut self, pose: CarPose, eye: Vec3, shell: &ShellDeformation) {
        let state = self.last_state;
        if state.headlight_level <= 0.005
            && state.brake <= 0.01
            && !state.reversing
            && state.rear_fog_level <= 0.01
            && state.taillight_intensity_l <= 0.005
            && state.taillight_intensity_r <= 0.005
        {
            return;
        }
        gl_use_material(&self.additive);
        self.additive
            .set_alpha_mode(crate::drive::scene::Alpha::Emissive as i32 as f32);

        for (idx, emitter) in self.rig.emitters.iter().enumerate() {
            let world_dir = (pose.rotation * emitter.local_dir).normalize_or_zero();
            let world_pos = pose.position + pose.rotation * emitter.local_pos + world_dir * 0.018;
            let to_cam = (eye - world_pos).normalize_or_zero();
            let facing_raw = to_cam.dot(world_dir);
            let facing = facing_raw.max(0.0);
            let has_optic = self.emitter_has_optic.get(idx).copied().unwrap_or(false);
            if has_optic {
                if facing_raw <= -0.75 {
                    continue;
                }
            } else if facing <= 0.02 {
                continue;
            }

            let (color, boost, size_scale) = match emitter.kind {
                LightKind::Headlight => {
                    let h = match emitter.side {
                        LightSide::Left => state.left_health.scale,
                        LightSide::Right => state.right_health.scale,
                    };
                    let power = state.headlight_level * h;
                    if power <= 0.01 {
                        continue;
                    }
                    let c = Color::new(1.0, 0.91, 0.72, 1.0);
                    let b = power * (3.2 + state.high_beam_level * 1.6);
                    (c, b, 0.95 + state.high_beam_level * 0.12)
                }
                LightKind::RallyPod => {
                    let h = self.emitter_scale.get(idx).copied().unwrap_or(1.0);
                    let power = state.headlight_level * (0.28 + state.high_beam_level * 0.72) * h;
                    if power <= 0.01 {
                        continue;
                    }
                    let c = Color::new(1.0, 0.95, 0.86, 1.0);
                    let b = power * (3.6 + state.high_beam_level * 1.8);
                    (c, b, 0.82 + state.high_beam_level * 0.12)
                }
                LightKind::Taillight => {
                    let h = match emitter.side {
                        LightSide::Left => state.left_tail_health.scale,
                        LightSide::Right => state.right_tail_health.scale,
                    };
                    let base = state.headlight_level * 1.05;
                    let brake_boost = state.brake.clamp(0.0, 1.0) * 3.1;
                    let b = (base + brake_boost) * h;
                    if b <= 0.02 {
                        continue;
                    }
                    let c = Color::new(1.0, 0.08, 0.03, 1.0);
                    (c, b, 0.82 + state.brake * 0.18)
                }
                LightKind::Reverse => {
                    if !state.reversing {
                        continue;
                    }
                    let h = self.emitter_scale.get(idx).copied().unwrap_or(1.0);
                    let b = 2.6 * h;
                    if b <= 0.02 {
                        continue;
                    }
                    (Color::new(0.95, 0.97, 1.0, 1.0), b, 0.75)
                }
                LightKind::CenterBrake => {
                    if state.brake <= 0.01 {
                        continue;
                    }
                    let h = self.emitter_scale.get(idx).copied().unwrap_or(1.0);
                    let b = state.brake.clamp(0.0, 1.0) * 3.4 * h;
                    if b <= 0.02 {
                        continue;
                    }
                    (Color::new(1.0, 0.06, 0.02, 1.0), b, 0.90)
                }
                LightKind::RearFog => {
                    if state.rear_fog_level <= 0.01 {
                        continue;
                    }
                    let h = self.emitter_scale.get(idx).copied().unwrap_or(1.0);
                    let b = state.rear_fog_level.clamp(0.0, 1.0) * 2.4 * h;
                    if b <= 0.02 {
                        continue;
                    }
                    (Color::new(1.0, 0.05, 0.02, 1.0), b, 0.85)
                }
                LightKind::TurnSignal => continue,
            };

            let disc_size = emitter.size * 0.36 * size_scale;
            let corona_size = emitter.size * 0.92 * size_scale;

            if has_optic {
                if let Some(optic) = self.optics.iter_mut().find(|o| o.emitter_index == idx) {
                    let optic_opacity = ((0.42 + 0.58 * facing.powf(0.45))
                        * smoothstep_f32(-0.75, -0.35, facing_raw))
                    .clamp(0.0, 1.0);
                    let optic_color = Color::new(color.r, color.g, color.b, optic_opacity).to_u8_array();
                    for i in 0..optic.mesh.vertices.len() {
                        let node = optic.shell_nodes[i];
                        let local = optic.local_positions[i]
                            + shell.offset(node)
                            + optic.local_normals[i] * 0.004;
                        optic.mesh.vertices[i].position = pose.position + pose.rotation * local;
                        optic.mesh.vertices[i].color = optic_color;
                    }
                    self.additive.set_emissive_boost(boost * 0.95);
                    draw_mesh(&optic.mesh);
                }

                // Subtle on-axis glare corona complementing the shaped optic (skip for slim CenterBrake bar).
                if emitter.kind != LightKind::CenterBrake && facing > 0.02 {
                    let (glare_mul, glare_boost, glare_pow) = if emitter.kind == LightKind::Taillight {
                        (0.32, 0.06, 2.8)
                    } else {
                        (0.58, 0.16, 2.6)
                    };
                    self.additive.set_emissive_boost(boost * glare_boost);
                    let glare_size = corona_size * glare_mul;
                    let cam_right = Vec3::Y.cross(to_cam).normalize_or_zero() * glare_size;
                    let cam_up = to_cam.cross(cam_right).normalize_or_zero() * glare_size;
                    let corona_opacity = facing.powf(glare_pow).clamp(0.0, 1.0);
                    draw_oriented_quad(
                        &mut self.quad,
                        &self.corona,
                        world_pos + to_cam * 0.025,
                        cam_right,
                        cam_up,
                        Color::new(color.r, color.g, color.b, corona_opacity),
                    );
                }
            } else if !matches!(emitter.kind, LightKind::CenterBrake | LightKind::RearFog) {
                // 1. Oriented lens disc anchored on the lamp housing.
                self.additive.set_emissive_boost(boost * 0.90);
                let lens_up_ref = if world_dir.y.abs() > 0.95 {
                    Vec3::Z
                } else {
                    Vec3::Y
                };
                let lens_right = lens_up_ref.cross(world_dir).normalize_or_zero() * disc_size;
                let lens_up = world_dir.cross(lens_right).normalize_or_zero() * disc_size;
                let lens_opacity = facing.powf(0.55).clamp(0.0, 1.0);
                draw_oriented_quad(
                    &mut self.quad,
                    &self.corona,
                    world_pos,
                    lens_right,
                    lens_up,
                    Color::new(color.r, color.g, color.b, lens_opacity),
                );

                // 2. Camera-facing HDR bloom corona, strongest directly on-axis.
                self.additive.set_emissive_boost(boost * 0.32);
                let cam_right = Vec3::Y.cross(to_cam).normalize_or_zero() * corona_size;
                let cam_up = to_cam.cross(cam_right).normalize_or_zero() * corona_size;
                let corona_opacity = facing.powf(1.6).clamp(0.0, 1.0);
                draw_oriented_quad(
                    &mut self.quad,
                    &self.corona,
                    world_pos + to_cam * 0.025,
                    cam_right,
                    cam_up,
                    Color::new(color.r, color.g, color.b, corona_opacity),
                );
            }
        }
        self.additive.set_emissive_boost(1.0);
        gl_use_default_material();
    }
}

fn draw_oriented_quad(
    quad: &mut Mesh,
    corona: &Texture2D,
    center: Vec3,
    right: Vec3,
    up: Vec3,
    color: Color,
) {
    for (vertex, (x, y)) in quad
        .vertices
        .iter_mut()
        .zip([(-1.0, 1.0), (1.0, 1.0), (1.0, -1.0), (-1.0, -1.0)])
    {
        *vertex = Vertex::new2(
            center + right * x + up * y,
            vec2(0.5 + x * 0.5, 0.5 - y * 0.5),
            color,
        );
    }
    quad.texture = Some(corona.clone());
    draw_mesh(quad);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn auto_headlights_hysteresis_and_dwell_prevent_flicker() {
        let mut ctrl = AutoHeadlightController::default();
        let step = |ctrl: &mut AutoHeadlightController, elev: f32, sky: Vec3, total_s: f32| -> (f32, f32) {
            let mut last = (0.0, 0.0);
            let steps = (total_s / 0.25).ceil() as usize;
            let dt = total_s / steps.max(1) as f32;
            for _ in 0..steps.max(1) {
                last = ctrl.update(elev, sky, Weather::Clear, 0.0, TimeOfDay::Auto, dt);
            }
            last
        };

        // Start in sunny midday: off immediately.
        let (low, high) = ctrl.update(45.0, vec3(0.36, 0.41, 0.47), Weather::Clear, 0.0, TimeOfDay::Auto, 0.0);
        assert_eq!(low, 0.0);
        assert_eq!(high, 0.0);

        // Brief dip below ON threshold (1.0 s < 3.0 s dwell): stays off.
        let (low, _) = step(&mut ctrl, 6.5, vec3(0.10, 0.10, 0.12), 1.0);
        assert_eq!(low, 0.0);

        // Sustained darkness (3.25 s total): switches ON and ramps smoothly.
        let (low, _) = step(&mut ctrl, 6.5, vec3(0.10, 0.10, 0.12), 2.25);
        assert!(low > 0.0, "expected headlights ramping on, got {low}");

        // Finish ramp and verify hysteresis band (sun 10.5 deg, ambient 0.45): must stay ON.
        let (low_band, _) = step(&mut ctrl, 10.5, vec3(0.14, 0.14, 0.14), 1.5);
        assert_eq!(low_band, 1.0);

        // Clearly bright (sun 20 deg) for 1.0 s: still ON because of dwell.
        let (low_hold, _) = step(&mut ctrl, 20.0, vec3(0.38, 0.42, 0.46), 1.0);
        assert_eq!(low_hold, 1.0);

        // Sustained brightness > 3.0 s: turns OFF.
        let (low_off, _) = step(&mut ctrl, 20.0, vec3(0.38, 0.42, 0.46), 2.5);
        assert!(low_off < 1.0, "expected headlights ramping off, got {low_off}");
    }

    #[test]
    fn auto_headlights_turn_on_in_heavy_rain_or_night() {
        let mut ctrl = AutoHeadlightController::default();
        let (low, high) = ctrl.update(-15.0, vec3(0.02, 0.03, 0.04), Weather::Clear, 0.0, TimeOfDay::Night, 0.0);
        assert_eq!(low, 1.0);
        assert_eq!(high, 1.0);

        // Preset switch snaps cleanly to overcast storm day.
        let (low_rain, high_rain) =
            ctrl.update(9.0, vec3(0.08, 0.09, 0.10), Weather::Rain(0.9), 0.9, TimeOfDay::Auto, 0.0);
        assert_eq!(low_rain, 1.0);
        assert_eq!(high_rain, 0.0);
    }

    #[test]
    fn parse_cin_lights_separates_main_headlights_and_rally_pods() {
        // Minimal CIN buffer: header u16 = 12, count = 4 front lamps (2 outer, 2 inner pods).
        let mut buf = vec![0u8; 12 + 4 + 4 * 40];
        buf[0..2].copy_from_slice(&12u16.to_le_bytes());
        buf[12..16].copy_from_slice(&4u32.to_le_bytes());
        let lamps: [(f32, f32, f32, u8); 4] = [
            (1.70, 0.05, -0.60, 8),
            (1.70, 0.05, 0.60, 8),
            (1.78, 0.06, -0.20, 8),
            (1.78, 0.06, 0.20, 8),
        ];
        for (i, (p0, p1, p2, typ)) in lamps.into_iter().enumerate() {
            let base = 16 + i * 40;
            buf[base..base + 4].copy_from_slice(&((p0 * 65536.0) as i32).to_le_bytes());
            buf[base + 4..base + 8].copy_from_slice(&((p1 * 65536.0) as i32).to_le_bytes());
            buf[base + 8..base + 12].copy_from_slice(&((p2 * 65536.0) as i32).to_le_bytes());
            buf[base + 12..base + 16].copy_from_slice(&(65536i32).to_le_bytes());
            buf[base + 24..base + 28].copy_from_slice(&((0.18 * 65536.0) as i32).to_le_bytes());
            buf[base + 32] = typ;
        }
        let rig = parse_cin_lights(&buf, 0.1, Vec3::ZERO, vec3(0.8, 0.5, 1.9)).unwrap();
        let main_count = rig.emitters.iter().filter(|e| e.kind == LightKind::Headlight).count();
        let pod_count = rig.emitters.iter().filter(|e| e.kind == LightKind::RallyPod).count();
        assert_eq!(main_count, 2);
        assert_eq!(pod_count, 2);
        assert!((rig.left_beam_pos.x - 0.60).abs() < 0.01);
        assert!((rig.right_beam_pos.x + 0.60).abs() < 0.01);
        assert!((rig.left_beam_pos.y - 0.15).abs() < 0.01);
    }

    #[test]
    fn emitter_health_responds_to_local_damage_and_g_jolts() {
        use crate::drive::damage::ShellLayer;
        let (mut shell, _) = ShellDeformation::from_body_positions(
            [
                (vec3(0.65, 0.1, 1.8), ShellLayer::Exterior),
                (vec3(-0.65, 0.1, 1.8), ShellLayer::Exterior),
                (vec3(0.65, 0.1, -1.8), ShellLayer::Exterior),
                (vec3(-0.65, 0.1, -1.8), ShellLayer::Exterior),
            ],
            [
                vec3(0.7, -0.3, 1.2),
                vec3(-0.7, -0.3, 1.2),
                vec3(0.7, -0.3, -1.2),
                vec3(-0.7, -0.3, -1.2),
            ],
            [0.32; 4],
        );
        let pos = vec3(0.65, 0.1, 1.8);
        let mut tracker = LampFlickerState::default();

        // Intact lamp stays steady even under strong jolts.
        let intact = tracker.step(&shell, pos, 0.0, 5.0, 0.016, 1);
        assert_eq!(intact.scale, 1.0);
        assert_eq!(intact.aim_offset, Vec3::ZERO);

        // Mild electrical harness damage (~0.25 fault): completely steady at 0 G.
        tracker.reset();
        for _ in 0..120 {
            let h = tracker.step(&shell, pos, 0.35, 0.0, 0.016, 0x11);
            assert_eq!(h.scale, 1.0, "mild fault must not flicker at 0 G");
            assert_eq!(h.aim_offset, Vec3::ZERO);
        }
        // Strong bump/jolt (> g_threshold) triggers a brief dip.
        let shocked = tracker.step(&shell, pos, 0.35, 3.0, 0.016, 0x11);
        assert!(shocked.scale < 1.0, "expected flicker dip on strong G jolt, got {}", shocked.scale);

        // Severe harness damage (~0.85 fault): spontaneous dropouts occur even at 0 G.
        tracker.reset();
        let mut saw_dropout = false;
        for _ in 0..300 {
            let h = tracker.step(&shell, pos, 0.92, 0.0, 0.016, 0x22);
            if h.scale < 0.5 {
                saw_dropout = true;
                break;
            }
        }
        assert!(saw_dropout, "expected spontaneous dropout at 0 G for severe electrical damage");

        // Severe local shell crush (>= 0.16 m): lamp is permanently dead.
        let _ = shell.apply_impact(pos, vec3(0.0, 0.0, -1.0), 85_000.0, 1230.0);
        tracker.reset();
        let dead = tracker.step(&shell, pos, 0.0, 0.0, 0.016, 0x11);
        assert_eq!(dead.scale, 0.0);
    }

    #[test]
    fn headlight_shadow_vp_projects_forward_point_inside_frustum() {
        let vp = compute_headlight_shadow_vp(
            vec3(0.6, 0.5, 1.8),
            vec3(-0.6, 0.5, 1.8),
            vec3(0.0, -0.05, 1.0),
            Vec3::Y,
            85.0,
        );
        assert!(vp.is_finite());
        let p = vp * vec4(0.0, 0.0, 15.0, 1.0);
        let ndc = p.truncate() / p.w;
        assert!(ndc.x.abs() < 1.0 && ndc.y.abs() < 1.0 && ndc.z > 0.0 && ndc.z < 1.0);
    }

    #[test]
    fn bounce_vpl_shifts_and_dims_when_one_headlight_is_broken() {
        let (pos_off, _, _, str_off) = compute_bounce_vpl(
            vec3(0.6, 0.5, 1.8),
            vec3(-0.6, 0.5, 1.8),
            Vec3::Z,
            0.0,
            0.0,
            0.0,
            None,
            0.0,
        );
        assert_eq!(pos_off, Vec3::ZERO);
        assert_eq!(str_off, 0.0);

        let (pos_both, _, _, str_both) = compute_bounce_vpl(
            vec3(0.6, 0.5, 1.8),
            vec3(-0.6, 0.5, 1.8),
            Vec3::Z,
            2.6,
            2.6,
            0.5,
            None,
            0.0,
        );
        let (pos_right_only, _, _, str_right) = compute_bounce_vpl(
            vec3(0.6, 0.5, 1.8),
            vec3(-0.6, 0.5, 1.8),
            Vec3::Z,
            0.0,
            2.6,
            0.5,
            None,
            0.0,
        );
        assert!(pos_both.x.abs() < 0.01);
        assert!((pos_right_only.x + 0.6).abs() < 0.01);
        assert!(str_right < str_both);
    }

    #[test]
    fn volumetric_scatter_scales_with_rain_snow_and_haze() {
        let clear = compute_volumetric_scatter(Weather::Clear, 0.0, 0.0);
        let mist = compute_volumetric_scatter(Weather::Mist, 0.5, 0.001);
        let rain = compute_volumetric_scatter(Weather::Rain(0.8), 0.5, 0.001);
        let snow = compute_volumetric_scatter(Weather::Snow(0.8), 0.5, 0.001);
        assert!(clear >= 0.005 && clear < 0.020, "expected crisp clear scatter < 0.020, got {clear}");
        assert!(mist > 0.50, "expected mist scatter > 0.50, got {mist}");
        assert!(rain > clear * 5.0);
        assert!(snow > rain);
        assert!(compute_volumetric_scatter(Weather::Snow(1.0), 1.0, 1.0) <= 1.15);
    }

    #[test]
    fn closest_point_on_triangle_returns_accurate_barycentrics() {
        let a = vec3(0.0, 0.0, 0.0);
        let b = vec3(1.0, 0.0, 0.0);
        let c = vec3(0.0, 1.0, 0.0);
        let (p, bary) = closest_point_on_triangle(vec3(0.25, 0.25, 0.5), a, b, c);
        assert!(p.distance(vec3(0.25, 0.25, 0.0)) < 1e-5);
        assert!((bary.x - 0.5).abs() < 1e-5);
        assert!((bary.y - 0.25).abs() < 1e-5);
        assert!((bary.z - 0.25).abs() < 1e-5);

        let (p_v, bary_v) = closest_point_on_triangle(vec3(-1.0, -1.0, 0.0), a, b, c);
        assert!(p_v.distance(a) < 1e-5);
        assert!((bary_v - vec3(1.0, 0.0, 0.0)).length() < 1e-5);
    }

    #[test]
    fn compute_optic_field_is_progressive_and_attenuates_bezel_and_paint() {
        let w = 32usize;
        let h = 32usize;
        let mut bytes = vec![0u8; w * h * 4];
        for y in 0..h {
            for x in 0..w {
                let idx = (y * w + x) * 4;
                let in_optic = (10..=22).contains(&x) && (12..=19).contains(&y);
                let in_bezel = (9..=23).contains(&x) && (11..=20).contains(&y) && !in_optic;
                let rgb = if in_optic {
                    [235, 232, 224] // bright headlight reflector
                } else if in_bezel {
                    [28, 28, 30] // dark rubber bezel/seal
                } else {
                    [210, 40, 35] // bright red car paint outside
                };
                bytes[idx] = rgb[0];
                bytes[idx + 1] = rgb[1];
                bytes[idx + 2] = rgb[2];
                bytes[idx + 3] = 255;
            }
        }
        let img = Image {
            bytes,
            width: w as u16,
            height: h as u16,
        };
        let field = compute_optic_field(
            &img,
            vec2(16.5 / w as f32, 15.5 / h as f32),
            120.0,
            0.18,
            LightKind::Headlight,
            &[],
        )
        .expect("expected valid optic field");
        let center = field.intensity[15 * w + 16];
        let mid = field.intensity[15 * w + 12];
        let bezel = field.intensity[11 * w + 16];
        let paint = field.intensity[2 * w + 2];
        // Progressive falloff from bulb core toward outer reflector, bezel, and paint.
        assert!(center > mid, "expected center ({center}) > mid ({mid})");
        assert!(mid > bezel, "expected mid ({mid}) > bezel ({bezel})");
        assert!(bezel > paint, "expected bezel ({bezel}) > paint ({paint})");
        assert!(mid > 0.15 && mid < 0.95, "expected smooth intermediate value, got {mid}");
        assert!(paint < 0.01, "expected far paint near zero, got {paint}");
    }

    #[test]
    fn compute_optic_field_headlight_transmits_through_shaded_reflector_while_keeping_modulation() {
        let w = 32usize;
        let h = 32usize;
        let mut bytes = vec![0u8; w * h * 4];
        for y in 0..h {
            for x in 0..w {
                let idx = (y * w + x) * 4;
                let in_optic = (10..=22).contains(&x) && (12..=19).contains(&y);
                let in_bezel = (9..=23).contains(&x) && (11..=20).contains(&y) && !in_optic;
                let rgb = if in_optic {
                    // Bright center, darker grey internal reflector shading on the left half
                    if x <= 14 {
                        [56, 56, 58]
                    } else {
                        [235, 232, 224]
                    }
                } else if in_bezel {
                    [20, 20, 22] // dark rubber bezel
                } else {
                    [210, 40, 35] // red bodywork paint
                };
                bytes[idx] = rgb[0];
                bytes[idx + 1] = rgb[1];
                bytes[idx + 2] = rgb[2];
                bytes[idx + 3] = 255;
            }
        }
        let img = Image {
            bytes,
            width: w as u16,
            height: h as u16,
        };
        let field = compute_optic_field(
            &img,
            vec2(17.5 / w as f32, 15.5 / h as f32),
            120.0,
            0.18,
            LightKind::Headlight,
            &[],
        )
        .expect("expected valid optic field");
        let bright = field.intensity[15 * w + 18];
        let shaded = field.intensity[15 * w + 13];
        let bezel = field.intensity[11 * w + 17];
        let paint = field.intensity[2 * w + 2];
        assert!(shaded > 0.35, "expected shaded grey reflector to transmit > 0.35, got {shaded}");
        assert!(bright > shaded, "expected texture modulation: bright ({bright}) > shaded ({shaded})");
        assert!(shaded > bezel, "expected shaded reflector ({shaded}) > bezel ({bezel})");
        assert!(paint < 0.01, "expected far paint near zero, got {paint}");
    }

    #[test]
    fn compute_optic_field_separates_multipart_rear_light_cluster() {
        let w = 48usize;
        let h = 24usize;
        let mut bytes = vec![0u8; w * h * 4];
        for y in 0..h {
            for x in 0..w {
                let idx = (y * w + x) * 4;
                let rgb = if (6..=18).contains(&y) && (4..=18).contains(&x) {
                    [210, 22, 18] // red brake/tail compartment
                } else if (6..=18).contains(&y) && (19..=20).contains(&x) {
                    [20, 20, 22] // dark internal divider
                } else if (6..=18).contains(&y) && (21..=31).contains(&x) {
                    [225, 225, 220] // white reverse compartment
                } else if (6..=18).contains(&y) && (32..=33).contains(&x) {
                    [20, 20, 22] // dark internal divider
                } else if (6..=18).contains(&y) && (34..=43).contains(&x) {
                    [225, 145, 20] // amber turn signal compartment
                } else {
                    [50, 55, 65] // dark grey bumper surround
                };
                bytes[idx] = rgb[0];
                bytes[idx + 1] = rgb[1];
                bytes[idx + 2] = rgb[2];
                bytes[idx + 3] = 255;
            }
        }
        let img = Image {
            bytes,
            width: w as u16,
            height: h as u16,
        };
        let tail = compute_optic_field(
            &img,
            vec2(11.5 / w as f32, 12.5 / h as f32),
            120.0,
            0.16,
            LightKind::Taillight,
            &[],
        )
        .expect("expected valid taillight field");
        let tail_red = tail.intensity[12 * w + 11];
        let tail_div = tail.intensity[12 * w + 19];
        let tail_white = tail.intensity[12 * w + 26];
        let tail_amber = tail.intensity[12 * w + 38];
        assert!(tail_red > 0.4, "expected red brake compartment lit, got {tail_red}");
        assert!(tail_red > tail_div * 4.0, "expected divider suppressed ({tail_div}) vs red ({tail_red})");
        assert!(tail_white < tail_red * 0.25, "expected white reverse suppressed ({tail_white}) vs red ({tail_red})");
        assert!(tail_amber < tail_red * 0.2, "expected amber indicator suppressed ({tail_amber}) vs red ({tail_red})");

        let rev = compute_optic_field(
            &img,
            vec2(26.5 / w as f32, 12.5 / h as f32),
            120.0,
            0.12,
            LightKind::Reverse,
            &[],
        )
        .expect("expected valid reverse field");
        let rev_white = rev.intensity[12 * w + 26];
        let rev_red = rev.intensity[12 * w + 11];
        assert!(rev_white > 0.4, "expected white reverse compartment lit, got {rev_white}");
        assert!(rev_red < rev_white * 0.2, "expected red brake compartment suppressed ({rev_red}) vs white ({rev_white})");
    }

    #[test]
    fn darker_red_taillight_with_dark_red_ribs_lights_evenly() {
        let w = 40usize;
        let h = 24usize;
        let mut bytes = vec![0u8; w * h * 4];
        for y in 0..h {
            for x in 0..w {
                let idx = (y * w + x) * 4;
                let rgb = if (6..=18).contains(&y) && (8..=32).contains(&x) {
                    if y % 3 == 0 {
                        [66, 0, 0] // dark red horizontal rib (206 right taillight)
                    } else {
                        [120, 2, 3] // darker red glass
                    }
                } else {
                    [10, 20, 90] // dark blue rear bumper paint
                };
                bytes[idx] = rgb[0];
                bytes[idx + 1] = rgb[1];
                bytes[idx + 2] = rgb[2];
                bytes[idx + 3] = 255;
            }
        }
        let img = Image {
            bytes,
            width: w as u16,
            height: h as u16,
        };
        let field = compute_optic_field(
            &img,
            vec2(20.5 / w as f32, 12.5 / h as f32),
            120.0,
            0.20,
            LightKind::Taillight,
            &[],
        )
        .expect("expected valid optic field for darker ribbed red taillight");
        let center = field.intensity[13 * w + 20];
        let across_rib = field.intensity[10 * w + 20];
        let outside_blue = field.intensity[2 * w + 20];
        assert!(center > 0.55, "expected bright center despite dark red lens, got {center}");
        assert!(across_rib > 0.25, "expected light to pass across dark red ribs, got {across_rib}");
        assert!(outside_blue < 0.05, "expected blue paint suppressed, got {outside_blue}");

        // Red-tinted Phase 1 reverse lens fallback.
        let rev = compute_optic_field(
            &img,
            vec2(20.5 / w as f32, 12.5 / h as f32),
            120.0,
            0.15,
            LightKind::Reverse,
            &[],
        )
        .expect("expected valid reverse optic field on red-tinted lens");
        assert!(rev.intensity[13 * w + 20] > 0.45);
    }

    #[test]
    fn phase1_206_rear_cluster_partitions_feux_and_recul_across_dark_red_ribs() {
        let w = 64usize;
        let h = 48usize;
        let mut bytes = vec![0u8; w * h * 4];
        for y in 0..h {
            for x in 0..w {
                let idx = (y * w + x) * 4;
                let in_lens = (10..=54).contains(&x) && (10..=36).contains(&y);
                let rgb = if in_lens {
                    if y % 2 == 0 {
                        [35, 0, 0] // strong dark red horizontal rib (206 right taillight)
                    } else {
                        [150, 2, 3] // red lens glass
                    }
                } else {
                    [12, 18, 82] // dark blue bumper surround
                };
                bytes[idx] = rgb[0];
                bytes[idx + 1] = rgb[1];
                bytes[idx + 2] = rgb[2];
                bytes[idx + 3] = 255;
            }
        }
        let img = Image {
            bytes,
            width: w as u16,
            height: h as u16,
        };
        let feux_pt = (32.0_f32, 29.0_f32);
        let recul_pt = (20.0_f32, 17.0_f32);
        let cli_pt = (44.0_f32, 17.0_f32);

        let feux = compute_optic_field(
            &img,
            vec2(feux_pt.0 / w as f32, feux_pt.1 / h as f32),
            120.0,
            0.20,
            LightKind::Taillight,
            &[recul_pt, cli_pt],
        )
        .expect("expected valid FEUX optic field");
        let feux_center = feux.intensity[29 * w + 32];
        let feux_side = feux.intensity[29 * w + 20];
        let feux_recul = feux.intensity[17 * w + 20];
        let feux_cli = feux.intensity[17 * w + 44];
        assert!(feux_center > 0.4, "expected FEUX center lit, got {feux_center}");
        assert!(feux_side > 0.25, "expected FEUX bottom strip evenly lit across ribs, got {feux_side}");
        assert!(feux_recul < 0.05, "expected upper RECUL dark when FEUX is lit, got {feux_recul}");
        assert!(feux_cli < 0.05, "expected upper CLI dark when FEUX is lit, got {feux_cli}");

        let recul = compute_optic_field(
            &img,
            vec2(recul_pt.0 / w as f32, recul_pt.1 / h as f32),
            120.0,
            0.15,
            LightKind::Reverse,
            &[feux_pt, cli_pt],
        )
        .expect("expected valid RECUL optic field");
        let recul_center = recul.intensity[17 * w + 20];
        let recul_feux = recul.intensity[29 * w + 32];
        let recul_cli = recul.intensity[17 * w + 44];
        assert!(recul_center > 0.4, "expected RECUL center lit, got {recul_center}");
        assert!(recul_feux < 0.05, "expected lower FEUX dark when RECUL is lit, got {recul_feux}");
        assert!(recul_cli < 0.05, "expected outer CLI dark when RECUL is lit, got {recul_cli}");
    }

    #[test]
    fn stratos_distant_inner_reverse_does_not_slice_round_taillight() {
        let w = 96usize;
        let h = 48usize;
        let mut bytes = vec![0u8; w * h * 4];
        for y in 0..h {
            for x in 0..w {
                let idx = (y * w + x) * 4;
                let dx = x as f32 - 32.0;
                let dy = y as f32 - 24.0;
                let rgb = if dx * dx + dy * dy <= 10.0 * 10.0 {
                    [200, 18, 16] // round red taillight
                } else {
                    [20, 20, 24]
                };
                bytes[idx] = rgb[0];
                bytes[idx + 1] = rgb[1];
                bytes[idx + 2] = rgb[2];
                bytes[idx + 3] = 255;
            }
        }
        let img = Image {
            bytes,
            width: w as u16,
            height: h as u16,
        };
        // Inner reverse lamp far away horizontally (> lim_x * 1.15) and slightly higher.
        let distant_reverse = (78.0_f32, 18.0_f32);
        let field = compute_optic_field(
            &img,
            vec2(32.5 / w as f32, 24.5 / h as f32),
            120.0,
            0.20,
            LightKind::Taillight,
            &[distant_reverse],
        )
        .expect("expected valid Stratos taillight field");
        let top_half = field.intensity[18 * w + 32];
        let bot_half = field.intensity[28 * w + 32];
        assert!(top_half > 0.25, "expected round taillight top half unclipped, got {top_half}");
        assert!(bot_half > 0.25, "expected round taillight bottom half lit, got {bot_half}");
    }

    #[test]
    fn auto_headlight_controller_reset_turns_lights_off() {
        let mut ctrl = AutoHeadlightController::default();
        let (hl, _hb) = ctrl.update(
            -10.0,
            Vec3::splat(0.01),
            Weather::Clear,
            0.0,
            TimeOfDay::Night,
            1.0,
        );
        assert!(hl > 0.5 && ctrl.is_on(), "expected headlights on at night");
        ctrl.reset();
        assert!(!ctrl.is_on(), "expected headlights off after reset");
    }
}
