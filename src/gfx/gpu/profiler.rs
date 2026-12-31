use std::sync::mpsc;

use super::GpuState;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum ProfileConsumer {
    DevHud = 1 << 0,
    PerfBench = 1 << 1,
    PerfOverlay = 1 << 2,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum SceneGpuScope {
    #[default]
    Other,
    Sky,
    Terrain,
    Scenery,
    Vehicle,
    Effects,
    Particles,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct GpuProfileStats {
    pub phys_width: u32,
    pub phys_height: u32,
    pub msaa_samples: u32,
    pub taa_active: bool,
    pub rt_active: bool,
    pub hdr_active: bool,
    pub shadow_draws: u32,
    pub shadow_tris: u32,
    pub mirror_draws: u32,
    pub mirror_tris: u32,
    pub main_draws: u32,
    pub main_tris: u32,
    pub ui_draws: u32,
    pub dyn_verts: u32,
    pub rt_draws: u32,
    pub rt_tris: u32,
    pub sky_draws: u32,
    pub sky_tris: u32,
    pub terrain_draws: u32,
    pub terrain_tris: u32,
    pub scenery_draws: u32,
    pub scenery_tris: u32,
    pub vehicle_draws: u32,
    pub vehicle_tris: u32,
    pub effects_draws: u32,
    pub effects_tris: u32,
    pub particles_draws: u32,
    pub has_gpu_timestamps: bool,
    pub has_subpass_timestamps: bool,
    pub sky_lut_ms: f64,
    pub shadow_c0_ms: f64,
    pub shadow_c1_ms: f64,
    pub shadow_headlight_ms: f64,
    pub mirrors_ms: f64,
    pub main_3d_ms: f64,
    pub rt_vehicle_ms: f64,
    pub rt_terrain_ms: f64,
    pub rt_scenery_ms: f64,
    pub rt_other_ms: f64,
    pub main_sky_ms: f64,
    pub main_terrain_ms: f64,
    pub main_scenery_ms: f64,
    pub main_vehicle_ms: f64,
    pub main_effects_ms: f64,
    pub main_particles_ms: f64,
    pub main_other_ms: f64,
    pub post_process_ms: f64,
    pub post_taa_ms: f64,
    pub post_depth_ms: f64,
    pub post_eye_adapt_ms: f64,
    pub post_bloom_ms: f64,
    pub post_lens_flare_ms: f64,
    pub post_scene_spatial_ms: f64,
    pub tonemap_ms: f64,
    pub ui2d_ms: f64,
    pub blit_ms: f64,
    pub particles_compute_ms: f64,
}

impl GpuProfileStats {
    pub fn rt_total_ms(&self) -> f64 {
        self.rt_vehicle_ms + self.rt_terrain_ms + self.rt_scenery_ms + self.rt_other_ms
    }

    pub fn main_subpass_sum_ms(&self) -> f64 {
        self.rt_total_ms()
            + self.main_sky_ms
            + self.main_terrain_ms
            + self.main_scenery_ms
            + self.main_vehicle_ms
            + self.main_effects_ms
            + self.main_particles_ms
            + self.main_other_ms
    }

    pub fn total_gpu_ms(&self) -> f64 {
        self.sky_lut_ms
            + self.shadow_c0_ms
            + self.shadow_c1_ms
            + self.shadow_headlight_ms
            + self.mirrors_ms
            + self.main_3d_ms
            + self.particles_compute_ms
            + self.post_process_ms
            + self.tonemap_ms
            + self.ui2d_ms
            + self.blit_ms
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum ProfileSpanKind {
    SkyLut,
    ShadowC0,
    ShadowC1,
    ShadowHeadlight,
    Mirror,
    Main3D,
    RtVehicle,
    RtTerrain,
    RtScenery,
    RtOther,
    MainSky,
    MainTerrain,
    MainScenery,
    MainVehicle,
    MainEffects,
    MainParticles,
    MainOther,
    PostTaa,
    #[allow(dead_code)]
    PostDepthResolve,
    PostEyeAdapt,
    PostBloom,
    PostLensFlare,
    PostSceneSpatial,
    Tonemap,
    Ui2D,
    Blit,
    ParticlesCompute,
}

impl ProfileSpanKind {
    pub(super) fn from_scope(scope: SceneGpuScope, use_rt: bool) -> Self {
        if use_rt {
            match scope {
                SceneGpuScope::Vehicle => Self::RtVehicle,
                SceneGpuScope::Terrain => Self::RtTerrain,
                SceneGpuScope::Scenery => Self::RtScenery,
                _ => Self::RtOther,
            }
        } else {
            match scope {
                SceneGpuScope::Sky => Self::MainSky,
                SceneGpuScope::Terrain => Self::MainTerrain,
                SceneGpuScope::Scenery => Self::MainScenery,
                SceneGpuScope::Vehicle => Self::MainVehicle,
                SceneGpuScope::Effects => Self::MainEffects,
                SceneGpuScope::Particles => Self::MainParticles,
                SceneGpuScope::Other => Self::MainOther,
            }
        }
    }
}

pub(super) const PROFILE_MAX_SLOTS: u32 = 256;
const PROFILE_RING_LEN: usize = 3;

enum RingSlotState {
    Idle,
    Pending(mpsc::Receiver<Result<(), wgpu::BufferAsyncError>>),
}

struct ProfileRingSlot {
    query_set: wgpu::QuerySet,
    resolve_buf: wgpu::Buffer,
    readback_buf: wgpu::Buffer,
    spans: Vec<(ProfileSpanKind, u32, u32)>,
    next_slot: u32,
    stats: GpuProfileStats,
    state: RingSlotState,
}

impl ProfileRingSlot {
    fn new(device: &wgpu::Device, idx: usize) -> Self {
        let query_set = device.create_query_set(&wgpu::QuerySetDescriptor {
            label: Some(&format!("cmr2-profile-ts-{idx}")),
            ty: wgpu::QueryType::Timestamp,
            count: PROFILE_MAX_SLOTS,
        });
        let size = u64::from(PROFILE_MAX_SLOTS) * 8;
        let resolve_buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some(&format!("cmr2-profile-resolve-{idx}")),
            size,
            usage: wgpu::BufferUsages::QUERY_RESOLVE | wgpu::BufferUsages::COPY_SRC,
            mapped_at_creation: false,
        });
        let readback_buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some(&format!("cmr2-profile-readback-{idx}")),
            size,
            usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
            mapped_at_creation: false,
        });
        Self {
            query_set,
            resolve_buf,
            readback_buf,
            spans: Vec::with_capacity(64),
            next_slot: 0,
            stats: GpuProfileStats::default(),
            state: RingSlotState::Idle,
        }
    }
}

pub(super) struct GpuProfiler {
    ring: Option<[ProfileRingSlot; PROFILE_RING_LEN]>,
    write_idx: usize,
    period_ns: f64,
    has_inside_pass_timestamps: bool,
    consumers: u8,
    backend_name: &'static str,
    adapter_name: String,
    pub(super) current: GpuProfileStats,
    pub(super) last: Option<GpuProfileStats>,
}

impl GpuProfiler {
    pub(super) fn new(
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        has_timestamps: bool,
        has_inside_pass_timestamps: bool,
        backend_name: &'static str,
        adapter_name: String,
    ) -> Self {
        let ring = has_timestamps
            .then(|| std::array::from_fn(|idx| ProfileRingSlot::new(device, idx)));
        Self {
            ring,
            write_idx: 0,
            period_ns: f64::from(queue.get_timestamp_period()),
            has_inside_pass_timestamps: has_timestamps && has_inside_pass_timestamps,
            consumers: 0,
            backend_name,
            adapter_name,
            current: GpuProfileStats::default(),
            last: None,
        }
    }

    pub(super) fn readback_enabled(&self) -> bool {
        self.consumers != 0
    }

    pub(super) fn set_consumer(&mut self, consumer: ProfileConsumer, enabled: bool) {
        let bit = consumer as u8;
        if enabled {
            self.consumers |= bit;
        } else {
            self.consumers &= !bit;
        }
    }

    pub(super) fn adapter_summary(&self) -> (&'static str, &str) {
        (self.backend_name, &self.adapter_name)
    }

    pub(super) fn alloc_span(
        &mut self,
        kind: ProfileSpanKind,
    ) -> Option<wgpu::RenderPassTimestampWrites<'_>> {
        if !self.readback_enabled() {
            return None;
        }
        let slot = &mut self.ring.as_mut()?[self.write_idx];
        if !matches!(slot.state, RingSlotState::Idle) || slot.next_slot + 2 > PROFILE_MAX_SLOTS {
            return None;
        }
        let s0 = slot.next_slot;
        let s1 = s0 + 1;
        slot.next_slot += 2;
        slot.spans.push((kind, s0, s1));
        Some(wgpu::RenderPassTimestampWrites {
            query_set: &slot.query_set,
            beginning_of_pass_write_index: Some(s0),
            end_of_pass_write_index: Some(s1),
        })
    }

    pub(super) fn alloc_compute_span(
        &mut self,
        kind: ProfileSpanKind,
    ) -> Option<wgpu::ComputePassTimestampWrites<'_>> {
        if !self.readback_enabled() {
            return None;
        }
        let slot = &mut self.ring.as_mut()?[self.write_idx];
        if !matches!(slot.state, RingSlotState::Idle) || slot.next_slot + 2 > PROFILE_MAX_SLOTS {
            return None;
        }
        let s0 = slot.next_slot;
        let s1 = s0 + 1;
        slot.next_slot += 2;
        slot.spans.push((kind, s0, s1));
        Some(wgpu::ComputePassTimestampWrites {
            query_set: &slot.query_set,
            beginning_of_pass_write_index: Some(s0),
            end_of_pass_write_index: Some(s1),
        })
    }

    pub(super) fn begin_subpass_scope(
        &mut self,
        rpass: &mut wgpu::RenderPass<'_>,
        active: &mut Option<(ProfileSpanKind, u32)>,
        next_kind: ProfileSpanKind,
    ) {
        if !self.readback_enabled() || !self.has_inside_pass_timestamps {
            return;
        }
        if active.map(|(k, _)| k) == Some(next_kind) {
            return;
        }
        let Some(ring) = self.ring.as_mut() else {
            return;
        };
        let slot = &mut ring[self.write_idx];
        if !matches!(slot.state, RingSlotState::Idle) || slot.next_slot >= PROFILE_MAX_SLOTS {
            return;
        }
        let idx = slot.next_slot;
        slot.next_slot += 1;
        rpass.write_timestamp(&slot.query_set, idx);
        if let Some((prev_kind, prev_idx)) = active.replace((next_kind, idx)) {
            slot.spans.push((prev_kind, prev_idx, idx));
        }
    }

    pub(super) fn end_subpass_scope(
        &mut self,
        rpass: &mut wgpu::RenderPass<'_>,
        active: &mut Option<(ProfileSpanKind, u32)>,
    ) {
        let Some((prev_kind, prev_idx)) = active.take() else {
            return;
        };
        if !self.readback_enabled() || !self.has_inside_pass_timestamps {
            return;
        }
        let Some(ring) = self.ring.as_mut() else {
            return;
        };
        let slot = &mut ring[self.write_idx];
        if !matches!(slot.state, RingSlotState::Idle) || slot.next_slot >= PROFILE_MAX_SLOTS {
            return;
        }
        let end_idx = slot.next_slot;
        slot.next_slot += 1;
        rpass.write_timestamp(&slot.query_set, end_idx);
        slot.spans.push((prev_kind, prev_idx, end_idx));
    }

    pub(super) fn record_draw_counts(&mut self, scope: SceneGpuScope, use_rt: bool, tris: u32) {
        let c = &mut self.current;
        if use_rt {
            c.rt_draws = c.rt_draws.saturating_add(1);
            c.rt_tris = c.rt_tris.saturating_add(tris);
        }
        match scope {
            SceneGpuScope::Sky => {
                c.sky_draws = c.sky_draws.saturating_add(1);
                c.sky_tris = c.sky_tris.saturating_add(tris);
            }
            SceneGpuScope::Terrain => {
                c.terrain_draws = c.terrain_draws.saturating_add(1);
                c.terrain_tris = c.terrain_tris.saturating_add(tris);
            }
            SceneGpuScope::Scenery => {
                c.scenery_draws = c.scenery_draws.saturating_add(1);
                c.scenery_tris = c.scenery_tris.saturating_add(tris);
            }
            SceneGpuScope::Vehicle => {
                c.vehicle_draws = c.vehicle_draws.saturating_add(1);
                c.vehicle_tris = c.vehicle_tris.saturating_add(tris);
            }
            SceneGpuScope::Effects => {
                c.effects_draws = c.effects_draws.saturating_add(1);
                c.effects_tris = c.effects_tris.saturating_add(tris);
            }
            SceneGpuScope::Particles => {
                c.particles_draws = c.particles_draws.saturating_add(1);
            }
            SceneGpuScope::Other => {}
        }
    }

    pub(super) fn resolve_into_encoder(&mut self, encoder: &mut wgpu::CommandEncoder) -> bool {
        if !self.readback_enabled() {
            return false;
        }
        let Some(ring) = &self.ring else {
            return false;
        };
        let slot = &ring[self.write_idx];
        if !matches!(slot.state, RingSlotState::Idle) || slot.next_slot == 0 {
            return false;
        }
        encoder.resolve_query_set(&slot.query_set, 0..slot.next_slot, &slot.resolve_buf, 0);
        encoder.copy_buffer_to_buffer(
            &slot.resolve_buf,
            0,
            &slot.readback_buf,
            0,
            u64::from(slot.next_slot) * 8,
        );
        true
    }

    pub(super) fn finish_frame(&mut self, device: &wgpu::Device, resolved: bool) {
        if resolved
            && let Some(ring) = &mut self.ring
        {
            let slot = &mut ring[self.write_idx];
            slot.stats = self.current;
            let byte_len = u64::from(slot.next_slot) * 8;
            let slice = slot.readback_buf.slice(0..byte_len);
            let (tx, rx) = mpsc::channel();
            slice.map_async(wgpu::MapMode::Read, move |res| {
                let _ = tx.send(res);
            });
            slot.state = RingSlotState::Pending(rx);
            self.write_idx = (self.write_idx + 1) % PROFILE_RING_LEN;
        } else if !self.readback_enabled() || self.ring.is_none() {
            self.last = Some(self.current);
        }

        if let Some(ring) = &mut self.ring {
            let _ = device.poll(wgpu::PollType::Poll);
            let ns_to_ms = self.period_ns * 1e-6;
            for offset in 0..PROFILE_RING_LEN {
                let idx = (self.write_idx + offset) % PROFILE_RING_LEN;
                let slot = &mut ring[idx];
                let ready = match &slot.state {
                    RingSlotState::Idle => continue,
                    RingSlotState::Pending(rx) => match rx.try_recv() {
                        Ok(Ok(())) => Some(true),
                        Ok(Err(_)) | Err(mpsc::TryRecvError::Disconnected) => Some(false),
                        Err(mpsc::TryRecvError::Empty) => None,
                    },
                };
                if let Some(ok) = ready {
                    if ok && slot.next_slot > 0 {
                        let byte_len = u64::from(slot.next_slot) * 8;
                        let slice = slot.readback_buf.slice(0..byte_len);
                        if let Ok(mapped) = slice.get_mapped_range() {
                            let ticks: Vec<u64> = mapped
                                .chunks_exact(8)
                                .filter_map(|b| b.try_into().ok().map(u64::from_le_bytes))
                                .collect();
                            accumulate_span_timings(&mut slot.stats, &slot.spans, &ticks, ns_to_ms);
                            slot.stats.has_gpu_timestamps = true;
                            slot.stats.has_subpass_timestamps = self.has_inside_pass_timestamps;
                            self.last = Some(slot.stats);
                        }
                        slot.readback_buf.unmap();
                    }
                    slot.spans.clear();
                    slot.next_slot = 0;
                    slot.state = RingSlotState::Idle;
                }
            }
        }

        self.current = GpuProfileStats::default();
    }
}

fn accumulate_span_timings(
    stats: &mut GpuProfileStats,
    spans: &[(ProfileSpanKind, u32, u32)],
    ticks: &[u64],
    ns_to_ms: f64,
) {
    for &(kind, s0, s1) in spans {
        if let (Some(&t0), Some(&t1)) = (ticks.get(s0 as usize), ticks.get(s1 as usize))
            && t1 >= t0
        {
            let ms = (t1 - t0) as f64 * ns_to_ms;
            if !ms.is_finite() || ms >= 10_000.0 {
                continue;
            }
            match kind {
                ProfileSpanKind::SkyLut => stats.sky_lut_ms += ms,
                ProfileSpanKind::ShadowC0 => stats.shadow_c0_ms += ms,
                ProfileSpanKind::ShadowC1 => stats.shadow_c1_ms += ms,
                ProfileSpanKind::ShadowHeadlight => stats.shadow_headlight_ms += ms,
                ProfileSpanKind::Mirror => stats.mirrors_ms += ms,
                ProfileSpanKind::Main3D => stats.main_3d_ms += ms,
                ProfileSpanKind::RtVehicle => stats.rt_vehicle_ms += ms,
                ProfileSpanKind::RtTerrain => stats.rt_terrain_ms += ms,
                ProfileSpanKind::RtScenery => stats.rt_scenery_ms += ms,
                ProfileSpanKind::RtOther => stats.rt_other_ms += ms,
                ProfileSpanKind::MainSky => stats.main_sky_ms += ms,
                ProfileSpanKind::MainTerrain => stats.main_terrain_ms += ms,
                ProfileSpanKind::MainScenery => stats.main_scenery_ms += ms,
                ProfileSpanKind::MainVehicle => stats.main_vehicle_ms += ms,
                ProfileSpanKind::MainEffects => stats.main_effects_ms += ms,
                ProfileSpanKind::MainParticles => stats.main_particles_ms += ms,
                ProfileSpanKind::MainOther => stats.main_other_ms += ms,
                ProfileSpanKind::PostTaa => {
                    stats.post_taa_ms += ms;
                    stats.post_process_ms += ms;
                }
                ProfileSpanKind::PostDepthResolve => {
                    stats.post_depth_ms += ms;
                    stats.post_process_ms += ms;
                }
                ProfileSpanKind::PostEyeAdapt => {
                    stats.post_eye_adapt_ms += ms;
                    stats.post_process_ms += ms;
                }
                ProfileSpanKind::PostBloom => {
                    stats.post_bloom_ms += ms;
                    stats.post_process_ms += ms;
                }
                ProfileSpanKind::PostLensFlare => {
                    stats.post_lens_flare_ms += ms;
                    stats.post_process_ms += ms;
                }
                ProfileSpanKind::PostSceneSpatial => {
                    stats.post_scene_spatial_ms += ms;
                    stats.post_process_ms += ms;
                }
                ProfileSpanKind::Tonemap => stats.tonemap_ms += ms,
                ProfileSpanKind::Ui2D => stats.ui2d_ms += ms,
                ProfileSpanKind::Blit => stats.blit_ms += ms,
                ProfileSpanKind::ParticlesCompute => stats.particles_compute_ms += ms,
            }
        }
    }
}

impl GpuState {
    pub fn set_gpu_timestamp_readback(&mut self, enabled: bool) {
        self.set_gpu_profile_consumer(ProfileConsumer::DevHud, enabled);
    }

    pub fn set_gpu_profile_consumer(&mut self, consumer: ProfileConsumer, enabled: bool) {
        if let Some(p) = &mut self.profiler {
            p.set_consumer(consumer, enabled);
        }
    }

    pub fn set_gpu_profile_scope(&mut self, scope: SceneGpuScope) {
        self.active.active_profile_scope = scope;
    }

    pub fn gpu_adapter_info(&self) -> (&'static str, String) {
        if let Some(p) = &self.profiler {
            let (b, n) = p.adapter_summary();
            (b, n.to_owned())
        } else {
            let info = self.adapter.get_info();
            let b = match info.backend {
                wgpu::Backend::Vulkan => "Vulkan",
                wgpu::Backend::Dx12 => "DX12",
                wgpu::Backend::Metal => "Metal",
                wgpu::Backend::Gl => "GL",
                _ => "GPU",
            };
            (b, info.name)
        }
    }

    pub fn last_profile_stats(&self) -> Option<GpuProfileStats> {
        self.profiler.as_ref().and_then(|p| p.last)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn accumulate_span_timings_sums_categories_and_post_process_invariant() {
        let mut stats = GpuProfileStats::default();
        let spans = [
            (ProfileSpanKind::Main3D, 0, 1),
            (ProfileSpanKind::Main3D, 2, 3),
            (ProfileSpanKind::RtVehicle, 4, 5),
            (ProfileSpanKind::PostDepthResolve, 6, 7),
            (ProfileSpanKind::PostEyeAdapt, 8, 9),
            (ProfileSpanKind::PostBloom, 10, 11),
            (ProfileSpanKind::PostLensFlare, 12, 13),
            (ProfileSpanKind::PostSceneSpatial, 14, 15),
            (ProfileSpanKind::Blit, 16, 17), // inverted: ignored
        ];
        let ticks = [
            100, 1100, 2000, 2500, 3000, 3400, 4000, 4100, 4100, 4250, 4250, 4500, 4500, 4700,
            4700, 5050, 6000, 5000,
        ];
        // period = 1000 ns -> ns_to_ms = 0.001
        accumulate_span_timings(&mut stats, &spans, &ticks, 1e-3);
        assert!((stats.main_3d_ms - 1.5).abs() < 1e-9);
        assert!((stats.rt_vehicle_ms - 0.4).abs() < 1e-9);
        let post_sum = stats.post_depth_ms
            + stats.post_eye_adapt_ms
            + stats.post_bloom_ms
            + stats.post_lens_flare_ms
            + stats.post_scene_spatial_ms;
        assert!((stats.post_process_ms - post_sum).abs() < 1e-9);
        assert!((stats.post_process_ms - 1.05).abs() < 1e-9);
        assert_eq!(stats.blit_ms, 0.0);
    }

    #[test]
    fn accumulate_span_timings_rejects_huge_glitch_ticks() {
        let mut stats = GpuProfileStats::default();
        let spans = [(ProfileSpanKind::MainTerrain, 0, 1)];
        let ticks = [0, 50_000_000]; // 50s at 1us/tick -> rejected
        accumulate_span_timings(&mut stats, &spans, &ticks, 1e-3);
        assert_eq!(stats.main_terrain_ms, 0.0);
    }

    #[test]
    fn profile_consumer_bitmask_is_independent() {
        let mut consumers = 0u8;
        let toggle = |mask: &mut u8, c: ProfileConsumer, on: bool| {
            if on {
                *mask |= c as u8;
            } else {
                *mask &= !(c as u8);
            }
        };
        toggle(&mut consumers, ProfileConsumer::DevHud, true);
        assert_ne!(consumers, 0);
        toggle(&mut consumers, ProfileConsumer::PerfOverlay, true);
        toggle(&mut consumers, ProfileConsumer::DevHud, false);
        assert_ne!(consumers, 0);
        toggle(&mut consumers, ProfileConsumer::PerfOverlay, false);
        assert_eq!(consumers, 0);
    }

    #[test]
    fn span_kind_from_scope_routes_rt_and_raster() {
        assert_eq!(
            ProfileSpanKind::from_scope(SceneGpuScope::Vehicle, true),
            ProfileSpanKind::RtVehicle
        );
        assert_eq!(
            ProfileSpanKind::from_scope(SceneGpuScope::Terrain, true),
            ProfileSpanKind::RtTerrain
        );
        assert_eq!(
            ProfileSpanKind::from_scope(SceneGpuScope::Scenery, true),
            ProfileSpanKind::RtScenery
        );
        assert_eq!(
            ProfileSpanKind::from_scope(SceneGpuScope::Sky, true),
            ProfileSpanKind::RtOther
        );
        assert_eq!(
            ProfileSpanKind::from_scope(SceneGpuScope::Sky, false),
            ProfileSpanKind::MainSky
        );
        assert_eq!(
            ProfileSpanKind::from_scope(SceneGpuScope::Effects, false),
            ProfileSpanKind::MainEffects
        );
    }
}
