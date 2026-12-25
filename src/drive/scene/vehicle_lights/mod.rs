mod controller;
mod optics;
#[cfg(test)]
mod tests;
mod visuals;

use std::path::Path;

use crate::Result;
use crate::drive::damage::{ShellDeformation, ShellLayer};
use crate::gfx::*;
use crate::{decode, u16_at, u32_at};

pub(in crate::drive::scene) use controller::{
    AutoHeadlightController, LampFlickerState, compute_bounce_vpl, compute_headlight_shadow_vp,
    compute_volumetric_scatter,
};
pub(in crate::drive::scene) use visuals::CarLightsVisuals;
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(in crate::drive::scene) enum LightKind {
    Headlight,
    RallyPod,
    Taillight,
    Reverse,
    CenterBrake,
    RearFog,
    TurnSignal,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(in crate::drive::scene) enum LightSide {
    Left,
    Right,
}

#[derive(Clone, Copy, Debug)]
pub(in crate::drive::scene) struct LightEmitter {
    pub local_pos: Vec3,
    pub local_dir: Vec3,
    pub size: f32,
    pub kind: LightKind,
    pub side: LightSide,
}

#[derive(Clone, Debug)]
pub(in crate::drive::scene) struct CarLightRig {
    pub emitters: Vec<LightEmitter>,
    pub left_beam_pos: Vec3,
    pub right_beam_pos: Vec3,
    pub left_tail_pos: Vec3,
    pub right_tail_pos: Vec3,
    pub reverse_pos: Vec3,
}

#[derive(Clone, Copy, Debug)]
pub(in crate::drive::scene) struct EmitterHealth {
    pub scale: f32,
    pub aim_offset: Vec3,
}

#[derive(Clone, Copy, Debug)]
pub(in crate::drive::scene) struct VehicleLightFrameState {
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
    pub(in crate::drive::scene) fn from_emitters(emitters: Vec<LightEmitter>, center: Vec3, half: Vec3) -> Self {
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

    pub(in crate::drive::scene) fn from_bounds(center: Vec3, half: Vec3) -> Self {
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

    pub(in crate::drive::scene) fn load(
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

pub(in crate::drive::scene) fn parse_cin_lights(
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
