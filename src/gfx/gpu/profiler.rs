use std::sync::mpsc;

use super::GpuState;

#[derive(Clone, Copy, Debug, Default)]
pub struct GpuProfileStats {
    pub phys_width: u32,
    pub phys_height: u32,
    pub msaa_samples: u32,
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
    pub has_gpu_timestamps: bool,
    pub shadow_c0_ms: f64,
    pub shadow_c1_ms: f64,
    pub mirrors_ms: f64,
    pub main_3d_ms: f64,
    pub post_process_ms: f64,
    pub tonemap_ms: f64,
    pub ui2d_ms: f64,
    pub blit_ms: f64,
    pub particles_compute_ms: f64,
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum ProfileSpanKind {
    ShadowC0,
    ShadowC1,
    Mirror,
    Main3D,
    PostProcess,
    Tonemap,
    Ui2D,
    Blit,
    ParticlesCompute,
}

pub(super) const PROFILE_MAX_SLOTS: u32 = 128;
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
            spans: Vec::with_capacity(16),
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
    pub(super) readback_enabled: bool,
    pub(super) current: GpuProfileStats,
    pub(super) last: Option<GpuProfileStats>,
}

impl GpuProfiler {
    pub(super) fn new(device: &wgpu::Device, queue: &wgpu::Queue, has_timestamps: bool) -> Self {
        let ring = has_timestamps
            .then(|| std::array::from_fn(|idx| ProfileRingSlot::new(device, idx)));
        Self {
            ring,
            write_idx: 0,
            period_ns: f64::from(queue.get_timestamp_period()),
            readback_enabled: false,
            current: GpuProfileStats::default(),
            last: None,
        }
    }

    pub(super) fn alloc_span(
        &mut self,
        kind: ProfileSpanKind,
    ) -> Option<wgpu::RenderPassTimestampWrites<'_>> {
        if !self.readback_enabled {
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
        if !self.readback_enabled {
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

    pub(super) fn resolve_into_encoder(&mut self, encoder: &mut wgpu::CommandEncoder) -> bool {
        if !self.readback_enabled {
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
        } else {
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
            match kind {
                ProfileSpanKind::ShadowC0 => stats.shadow_c0_ms += ms,
                ProfileSpanKind::ShadowC1 => stats.shadow_c1_ms += ms,
                ProfileSpanKind::Mirror => stats.mirrors_ms += ms,
                ProfileSpanKind::Main3D => stats.main_3d_ms += ms,
                ProfileSpanKind::PostProcess => stats.post_process_ms += ms,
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
        if let Some(p) = &mut self.profiler {
            p.readback_enabled = enabled;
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
    fn accumulate_span_timings_sums_categories_and_ignores_inverted_ticks() {
        let mut stats = GpuProfileStats::default();
        let spans = [
            (ProfileSpanKind::Main3D, 0, 1),
            (ProfileSpanKind::Main3D, 2, 3),
            (ProfileSpanKind::PostProcess, 4, 5),
            (ProfileSpanKind::Blit, 6, 7), // inverted: ignored
        ];
        let ticks = [100, 1100, 2000, 2500, 3000, 3250, 5000, 4000];
        // period = 1000 ns -> ns_to_ms = 0.001
        accumulate_span_timings(&mut stats, &spans, &ticks, 1e-3);
        assert!((stats.main_3d_ms - 1.5).abs() < 1e-9);
        assert!((stats.post_process_ms - 0.25).abs() < 1e-9);
        assert_eq!(stats.blit_ms, 0.0);
    }
}
