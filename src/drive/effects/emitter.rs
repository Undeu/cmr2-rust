use glam::Vec3;

use crate::gfx::color_space::srgb_to_linear_f32;
use crate::gfx::{
    Color, GpuSpawnEmitter, PARTICLE_KIND_GLASS_SHARD, PARTICLE_KIND_GRASS_LEAF,
    PARTICLE_KIND_GRAVEL, PARTICLE_KIND_MUD_CLUMP, PARTICLE_KIND_MUD_WATER_DROP,
    PARTICLE_KIND_PAINT_CHIP, PARTICLE_KIND_SNOW_CHUNK, PARTICLE_KIND_SNOW_POWDER,
    PARTICLE_KIND_SOIL, PARTICLE_KIND_SPARK, PARTICLE_KIND_WATER_DROP, pack_particle_meta,
};

use super::super::terrain::SurfaceKind;

#[derive(Clone, Copy, Debug, PartialEq)]
pub(in crate::drive) struct GranuleProfile {
    pub coarse_kind: u32,
    pub fine_kind: u32,
    pub water_kind: u32,
    pub size_scale: f32,
    pub mass_scale: f32,
    pub restitution: f32,
    pub albedo_darken: f32,
    pub gloss: f32,
    pub drag_coeff: f32,
    pub wake_coupling: f32,
    pub water_fraction: f32,
}

#[inline]
fn lerp(a: f32, b: f32, t: f32) -> f32 {
    a + (b - a) * t
}

#[inline]
fn smooth01(t: f32) -> f32 {
    let x = t.clamp(0.0, 1.0);
    x * x * (3.0 - 2.0 * x)
}

/// Physical agglomeration law driven by `SurfaceKind` and `wetness` (0.0 = dry, 1.0 = soaked).
///
/// - `Gravel`: humidity barely changes pebble size (`1.0x` -> `1.16x`), darkens stones,
///   adds slight mass and glossy sheen, reduces bounce slightly, and spawns water mist/drops.
/// - `Soil` -> `Mud`: humidity strongly agglomerates soil into heavy, dark, glossy mud clods
///   (up to ~`2.5x` on soaked soil, `1.95x..2.70x` on UK `Mud`) with very low restitution so
///   clods splat/stick rather than bouncing like marbles, plus muddy water spray.
/// - `Snow`: dry crystals are light and highly wake-coupled; wet snow forms heavier slushy clumps.
/// - `Asphalt` / `Road`: zero clumps; only fine water droplets proportional to wetness.
pub(in crate::drive) fn agglomeration_profile(kind: SurfaceKind, wetness: f32) -> GranuleProfile {
    let w = wetness.clamp(0.0, 1.0);
    let ws = smooth01(w);
    match kind {
        SurfaceKind::Gravel => GranuleProfile {
            coarse_kind: PARTICLE_KIND_GRAVEL,
            fine_kind: PARTICLE_KIND_GRAVEL,
            water_kind: PARTICLE_KIND_WATER_DROP,
            size_scale: lerp(1.0, 1.16, ws),
            mass_scale: lerp(1.0, 1.25, ws),
            restitution: lerp(0.48, 0.36, ws),
            albedo_darken: lerp(1.0, 0.58, ws),
            gloss: lerp(0.08, 0.62, ws),
            drag_coeff: lerp(0.45, 0.38, ws),
            wake_coupling: lerp(0.18, 0.12, ws),
            water_fraction: 0.35 * ws,
        },
        SurfaceKind::Soil | SurfaceKind::SoilGrassEdge => {
            let clump_t = smooth01((w - 0.12) / 0.88);
            let is_clump = w >= 0.45;
            GranuleProfile {
                coarse_kind: if is_clump {
                    PARTICLE_KIND_MUD_CLUMP
                } else {
                    PARTICLE_KIND_SOIL
                },
                fine_kind: if is_clump {
                    PARTICLE_KIND_MUD_CLUMP
                } else {
                    PARTICLE_KIND_SOIL
                },
                water_kind: PARTICLE_KIND_MUD_WATER_DROP,
                size_scale: lerp(0.95, 2.50, clump_t),
                mass_scale: lerp(0.90, 3.80, clump_t),
                restitution: lerp(0.42, 0.06, clump_t),
                albedo_darken: lerp(1.0, 0.44, clump_t),
                gloss: lerp(0.05, 0.78, clump_t),
                drag_coeff: lerp(0.75, 0.28, clump_t),
                wake_coupling: lerp(0.32, 0.06, clump_t),
                water_fraction: 0.45 * clump_t,
            }
        }
        SurfaceKind::Mud => GranuleProfile {
            coarse_kind: PARTICLE_KIND_MUD_CLUMP,
            fine_kind: PARTICLE_KIND_MUD_CLUMP,
            water_kind: PARTICLE_KIND_MUD_WATER_DROP,
            size_scale: lerp(2.05, 2.85, ws),
            mass_scale: lerp(3.00, 4.20, ws),
            restitution: lerp(0.09, 0.05, ws),
            albedo_darken: lerp(0.62, 0.38, ws),
            gloss: lerp(0.65, 0.94, ws),
            drag_coeff: 0.24,
            wake_coupling: 0.05,
            water_fraction: 0.28 + 0.28 * ws,
        },
        SurfaceKind::PackedSnow
        | SurfaceKind::GrainySnow
        | SurfaceKind::SnowBank
        | SurfaceKind::SnowField
        | SurfaceKind::SnowScrub => {
            let slush_t = smooth01(w);
            let deep = matches!(
                kind,
                SurfaceKind::SnowBank | SurfaceKind::SnowField | SurfaceKind::SnowScrub
            );
            GranuleProfile {
                coarse_kind: PARTICLE_KIND_SNOW_CHUNK,
                fine_kind: PARTICLE_KIND_SNOW_POWDER,
                water_kind: PARTICLE_KIND_WATER_DROP,
                size_scale: lerp(if deep { 1.08 } else { 0.95 }, 1.50, slush_t),
                mass_scale: lerp(0.55, 1.55, slush_t),
                restitution: lerp(0.12, 0.05, slush_t),
                albedo_darken: lerp(1.0, 0.86, slush_t),
                gloss: lerp(0.12, 0.45, slush_t),
                drag_coeff: lerp(1.35, 0.65, slush_t),
                wake_coupling: lerp(1.35, 0.42, slush_t),
                water_fraction: 0.12 * slush_t,
            }
        }
        SurfaceKind::Grass => GranuleProfile {
            coarse_kind: PARTICLE_KIND_GRASS_LEAF,
            fine_kind: PARTICLE_KIND_GRASS_LEAF,
            water_kind: PARTICLE_KIND_WATER_DROP,
            size_scale: lerp(1.0, 1.20, ws),
            mass_scale: lerp(0.45, 0.72, ws),
            restitution: lerp(0.22, 0.10, ws),
            albedo_darken: lerp(1.0, 0.66, ws),
            gloss: lerp(0.10, 0.45, ws),
            drag_coeff: 1.45,
            wake_coupling: lerp(0.88, 0.50, ws),
            water_fraction: 0.25 * ws,
        },
        SurfaceKind::Ice => GranuleProfile {
            coarse_kind: PARTICLE_KIND_SNOW_CHUNK,
            fine_kind: PARTICLE_KIND_SNOW_POWDER,
            water_kind: PARTICLE_KIND_WATER_DROP,
            size_scale: 0.85,
            mass_scale: 0.90,
            restitution: 0.42,
            albedo_darken: 1.0,
            gloss: 0.85,
            drag_coeff: 0.65,
            wake_coupling: 0.65,
            water_fraction: 0.15 * ws,
        },
        SurfaceKind::ShallowWater | SurfaceKind::DeepWater => {
            let deep = kind == SurfaceKind::DeepWater;
            GranuleProfile {
                coarse_kind: PARTICLE_KIND_WATER_DROP,
                fine_kind: PARTICLE_KIND_WATER_DROP,
                water_kind: PARTICLE_KIND_WATER_DROP,
                size_scale: if deep { 1.45 } else { 1.0 },
                mass_scale: 1.0,
                restitution: 0.0,
                albedo_darken: 1.0,
                gloss: 0.95,
                drag_coeff: 0.95,
                wake_coupling: if deep { 0.85 } else { 1.05 },
                water_fraction: 1.0,
            }
        }
        SurfaceKind::Asphalt | SurfaceKind::Road | SurfaceKind::Rock | SurfaceKind::Default => {
            GranuleProfile {
                coarse_kind: PARTICLE_KIND_WATER_DROP,
                fine_kind: PARTICLE_KIND_WATER_DROP,
                water_kind: PARTICLE_KIND_WATER_DROP,
                size_scale: 1.0,
                mass_scale: 1.0,
                restitution: 0.0,
                albedo_darken: 1.0,
                gloss: 0.90,
                drag_coeff: 1.10,
                wake_coupling: 1.15,
                water_fraction: ws,
            }
        }
    }
}

#[derive(Clone, Copy)]
pub(in crate::drive) struct EmitterRing {
    cursor: u32,
    capacity: u32,
    seed: u32,
}

impl EmitterRing {
    pub(in crate::drive) fn new(capacity: u32) -> Self {
        Self {
            cursor: 0,
            capacity: capacity.max(1024),
            seed: 0x9E37_79B9,
        }
    }

    pub(in crate::drive) fn reset(&mut self) {
        self.cursor = 0;
        self.seed = 0x9E37_79B9;
    }

    pub(in crate::drive) fn set_capacity(&mut self, capacity: u32) {
        self.capacity = capacity.max(1024);
        self.cursor %= self.capacity;
    }

    pub(in crate::drive) fn cursor(&self) -> u32 {
        self.cursor
    }

    #[inline]
    fn next_seed(&mut self) -> u32 {
        self.seed = self.seed.wrapping_mul(747_796_405).wrapping_add(2_891_336_453);
        self.seed
    }

    #[allow(clippy::too_many_arguments)]
    pub(in crate::drive) fn make_emitter(
        &mut self,
        origin: Vec3,
        base_vel: Vec3,
        vel_spread: f32,
        axis: Vec3,
        pos_radius: f32,
        linear_rgb: [f32; 3],
        alpha_or_gloss: f32,
        size_min: f32,
        size_max: f32,
        life_min: f32,
        life_max: f32,
        kind: u32,
        restitution: f32,
        wake_coupling: f32,
        drag_coeff: f32,
        count: u32,
    ) -> Option<GpuSpawnEmitter> {
        let count = count.min(64);
        if count == 0 {
            return None;
        }
        let cursor_start = self.cursor;
        self.cursor = (self.cursor + count) % self.capacity;
        let seed = self.next_seed();
        let packed = pack_particle_meta(kind, restitution, wake_coupling, seed);
        Some(GpuSpawnEmitter {
            pos_count: [origin.x, origin.y, origin.z, f32::from_bits(count)],
            vel_spread: [base_vel.x, base_vel.y, base_vel.z, vel_spread.max(0.0)],
            dir_radius: [axis.x, axis.y, axis.z, pos_radius.max(0.0)],
            color_alpha: [
                linear_rgb[0].max(0.0),
                linear_rgb[1].max(0.0),
                linear_rgb[2].max(0.0),
                alpha_or_gloss,
            ],
            params_a: [
                size_min.max(0.002),
                size_max.max(size_min.max(0.002)),
                life_min.max(0.05),
                life_max.max(life_min.max(0.05)),
            ],
            params_b: [
                f32::from_bits(cursor_start),
                f32::from_bits(packed),
                drag_coeff.max(0.0),
                f32::from_bits(seed),
            ],
        })
    }

    /// Splits a wheel/surface burst into a realistic 20% coarse clods/pebbles + 80% fine grains/spray
    /// plus an optional wet/muddy water droplet curtain driven by `agglomeration_profile`.
    #[allow(clippy::too_many_arguments)]
    pub(in crate::drive) fn push_surface_burst(
        &mut self,
        out: &mut Vec<GpuSpawnEmitter>,
        kind: SurfaceKind,
        wetness: f32,
        origin: Vec3,
        base_vel: Vec3,
        vel_spread: f32,
        axis: Vec3,
        pos_radius: f32,
        sampled_srgb: Color,
        total_count: u32,
        base_size: f32,
        size_scale_override: f32,
    ) {
        if total_count == 0 {
            return;
        }
        let prof = agglomeration_profile(kind, wetness);
        let lin_rgb = [
            srgb_to_linear_f32(sampled_srgb.r) * prof.albedo_darken,
            srgb_to_linear_f32(sampled_srgb.g) * prof.albedo_darken,
            srgb_to_linear_f32(sampled_srgb.b) * prof.albedo_darken,
        ];

        // Pure water / wet asphalt path: only translucent droplet spray.
        if matches!(
            kind,
            SurfaceKind::Asphalt
                | SurfaceKind::Road
                | SurfaceKind::Rock
                | SurfaceKind::Default
                | SurfaceKind::ShallowWater
                | SurfaceKind::DeepWater
        ) {
            if prof.water_fraction <= 0.01 {
                return;
            }
            let water_rgb = if matches!(kind, SurfaceKind::ShallowWater | SurfaceKind::DeepWater) {
                [0.64, 0.78, 0.88]
            } else {
                [0.58, 0.68, 0.76]
            };
            let s = (base_size * prof.size_scale * size_scale_override).max(0.012);
            if let Some(em) = self.make_emitter(
                origin,
                base_vel,
                vel_spread * 1.15,
                axis,
                pos_radius,
                water_rgb,
                (0.55 + 0.35 * prof.water_fraction).clamp(0.45, 0.88),
                s * 0.85,
                s * 2.1,
                0.35,
                1.05,
                PARTICLE_KIND_WATER_DROP,
                0.0,
                prof.wake_coupling,
                prof.drag_coeff,
                total_count,
            ) {
                out.push(em);
            }
            return;
        }

        // Split off secondary water/mud-water curtain proportional to wetness.
        let water_count = ((total_count as f32) * prof.water_fraction * 0.55).round() as u32;
        let solid_total = total_count.saturating_sub(water_count / 2);
        let coarse_count = ((solid_total as f32) * 0.20).round().max(if solid_total >= 3 { 1.0 } else { 0.0 }) as u32;
        let fine_count = solid_total.saturating_sub(coarse_count);

        let scale = prof.size_scale * size_scale_override;
        let coarse_min = base_size * 1.15 * scale;
        let coarse_max = base_size * 2.10 * scale;
        let fine_min = base_size * 0.48 * scale;
        let fine_max = base_size * 0.98 * scale;

        if coarse_count > 0
            && let Some(em) = self.make_emitter(
                origin,
                base_vel * 0.92,
                vel_spread * 0.88,
                axis,
                pos_radius,
                lin_rgb,
                prof.gloss,
                coarse_min,
                coarse_max,
                0.95,
                2.05,
                prof.coarse_kind,
                prof.restitution,
                (prof.wake_coupling * 0.55).clamp(0.02, 1.5),
                prof.drag_coeff * 0.85,
                coarse_count,
            )
        {
            out.push(em);
        }

        if fine_count > 0 {
            let fine_alpha = if prof.fine_kind == PARTICLE_KIND_SNOW_POWDER {
                0.86
            } else {
                prof.gloss
            };
            let (f_min, f_max) = if prof.fine_kind == PARTICLE_KIND_SNOW_POWDER {
                (fine_min * 1.65, fine_max * 2.10)
            } else {
                (fine_min, fine_max)
            };
            if let Some(em) = self.make_emitter(
                origin,
                base_vel,
                vel_spread * 1.18,
                axis,
                pos_radius * 1.15,
                lin_rgb,
                fine_alpha,
                f_min,
                f_max,
                if prof.fine_kind == PARTICLE_KIND_SNOW_POWDER { 0.75 } else { 0.70 },
                if prof.fine_kind == PARTICLE_KIND_SNOW_POWDER { 2.15 } else { 1.60 },
                prof.fine_kind,
                prof.restitution,
                prof.wake_coupling,
                prof.drag_coeff,
                fine_count,
            ) {
                out.push(em);
            }
        }

        if water_count > 0 {
            let is_mud_drop = prof.water_kind == PARTICLE_KIND_MUD_WATER_DROP;
            let drop_rgb = if is_mud_drop {
                [
                    (lin_rgb[0] * 0.95 + 0.04).min(0.24),
                    (lin_rgb[1] * 0.85 + 0.03).min(0.18),
                    (lin_rgb[2] * 0.72 + 0.02).min(0.12),
                ]
            } else {
                [0.54, 0.64, 0.72]
            };
            if let Some(em) = self.make_emitter(
                origin,
                base_vel * 1.06 + axis * 0.40,
                vel_spread * 1.25,
                axis,
                pos_radius * 1.2,
                drop_rgb,
                if is_mud_drop { 0.42 } else { 0.38 },
                0.011,
                if is_mud_drop { 0.026 } else { 0.028 },
                0.32,
                0.82,
                prof.water_kind,
                0.0,
                0.78,
                0.95,
                water_count,
            ) {
                out.push(em);
            }
        }
    }

    pub(in crate::drive) fn push_sparks(
        &mut self,
        out: &mut Vec<GpuSpawnEmitter>,
        origin: Vec3,
        base_vel: Vec3,
        spread: f32,
        normal: Vec3,
        count: u32,
    ) {
        if let Some(em) = self.make_emitter(
            origin,
            base_vel,
            spread,
            normal,
            0.05,
            [1.0, 0.72, 0.25],
            3050.0,
            0.007,
            0.014,
            0.26,
            0.56,
            PARTICLE_KIND_SPARK,
            0.56,
            0.12,
            1.15,
            count,
        ) {
            out.push(em);
        }
    }

    pub(in crate::drive) fn push_glass_shards(
        &mut self,
        out: &mut Vec<GpuSpawnEmitter>,
        origin: Vec3,
        base_vel: Vec3,
        count: u32,
    ) {
        if let Some(em) = self.make_emitter(
            origin,
            base_vel,
            4.8,
            Vec3::Y,
            0.18,
            [0.62, 0.80, 0.96],
            0.96,
            0.022,
            0.068,
            1.10,
            1.75,
            PARTICLE_KIND_GLASS_SHARD,
            0.46,
            0.16,
            0.55,
            count,
        ) {
            out.push(em);
        }
    }

    pub(in crate::drive) fn push_paint_chips(
        &mut self,
        out: &mut Vec<GpuSpawnEmitter>,
        origin: Vec3,
        base_vel: Vec3,
        count: u32,
    ) {
        if let Some(em) = self.make_emitter(
            origin,
            base_vel,
            4.2,
            Vec3::Y,
            0.14,
            [0.75, 0.76, 0.78],
            0.55,
            0.025,
            0.085,
            0.95,
            1.50,
            PARTICLE_KIND_PAINT_CHIP,
            0.35,
            0.25,
            0.85,
            count,
        ) {
            out.push(em);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn agglomeration_law_keeps_gravel_stable_and_grows_soil_mud_heavily() {
        let gravel_dry = agglomeration_profile(SurfaceKind::Gravel, 0.0);
        let gravel_wet = agglomeration_profile(SurfaceKind::Gravel, 1.0);
        let gravel_ratio = gravel_wet.size_scale / gravel_dry.size_scale;
        assert!(
            (1.0..=1.22).contains(&gravel_ratio),
            "gravel size should barely change with humidity, got ratio {gravel_ratio:.3}"
        );
        assert!(
            gravel_wet.albedo_darken < gravel_dry.albedo_darken,
            "wet gravel must darken"
        );
        assert!(
            gravel_wet.restitution >= 0.30,
            "wet gravel pebbles must still bounce crisply, got {}",
            gravel_wet.restitution
        );
        assert!(gravel_wet.water_fraction > 0.25);

        let soil_dry = agglomeration_profile(SurfaceKind::Soil, 0.0);
        let soil_wet = agglomeration_profile(SurfaceKind::Soil, 1.0);
        let soil_ratio = soil_wet.size_scale / soil_dry.size_scale;
        assert!(
            soil_ratio >= 2.0,
            "soaked soil must agglomerate strongly into mud clods, got ratio {soil_ratio:.3}"
        );
        assert!(
            soil_wet.mass_scale > soil_dry.mass_scale * 3.0,
            "mud clods must be much heavier than dry soil"
        );
        assert!(
            soil_wet.restitution <= 0.10,
            "wet mud clods must splat/stick instead of bouncing, got {}",
            soil_wet.restitution
        );
        assert_eq!(soil_wet.coarse_kind, PARTICLE_KIND_MUD_CLUMP);
        assert!(soil_wet.water_fraction > 0.30);

        let mud_wet = agglomeration_profile(SurfaceKind::Mud, 0.9);
        assert!(mud_wet.size_scale >= 2.2);
        assert!(mud_wet.restitution <= 0.09);

        let snow_dry = agglomeration_profile(SurfaceKind::SnowBank, 0.0);
        let snow_wet = agglomeration_profile(SurfaceKind::SnowBank, 1.0);
        assert!(snow_wet.size_scale > snow_dry.size_scale * 1.3);
        assert!(snow_dry.wake_coupling > snow_wet.wake_coupling * 2.0);
    }

    #[test]
    fn emitter_ring_splits_coarse_fine_and_wraps_cursor() {
        let mut ring = EmitterRing::new(1024);
        let mut out = Vec::new();
        ring.push_surface_burst(
            &mut out,
            SurfaceKind::Gravel,
            0.0,
            Vec3::ZERO,
            Vec3::new(0.0, 2.0, -8.0),
            2.0,
            Vec3::Y,
            0.1,
            Color::new(0.6, 0.5, 0.4, 1.0),
            20,
            0.025,
            1.0,
        );
        assert_eq!(out.len(), 2, "dry gravel emits coarse (20%) + fine (80%)");
        let c0 = out[0].pos_count[3].to_bits();
        let c1 = out[1].pos_count[3].to_bits();
        assert_eq!(c0, 4);
        assert_eq!(c1, 16);
        assert_eq!(ring.cursor(), 20);

        ring.reset();
        assert_eq!(ring.cursor(), 0);
    }
}
