use std::{
    sync::{
        Arc, Condvar, Mutex,
        atomic::{AtomicU64, Ordering},
    },
    thread::{self, JoinHandle},
};

use audionimbus as steam;
use glam::vec3;

use crate::Result;

use super::{
    AMBISONICS_ORDER, BLOCK, IR_CHANNELS, IR_DURATION, Layout, REFLECTION_GAIN, ReflectionPaths,
    Reflections, SOURCES, geometry::point, simulation::try_sources,
};

enum WetDecoder {
    Panning(steam::AmbisonicsPanningEffect),
    Binaural {
        effect: steam::AmbisonicsBinauralEffect,
        hrtf: steam::Hrtf,
    },
}

pub(super) struct WetBus {
    reflections: [steam::ReflectionEffect<steam::Convolution>; SOURCES],
    mixer: steam::ReflectionMixer<steam::Convolution>,
    rotation: steam::AmbisonicsRotationEffect,
    decoder: WetDecoder,
    pub(super) params: [Option<Reflections>; SOURCES],
    inputs: [Vec<f32>; SOURCES],
    scratch: Vec<f32>,
    field: Vec<f32>,
    rotated: Vec<f32>,
    speakers: Vec<f32>,
    channel_map: [Option<usize>; 8],
    count: usize,
    cursor: usize,
}

impl WetBus {
    pub(super) fn new(
        context: &steam::Context,
        settings: &steam::AudioSettings,
        layout: &Layout,
        hrtf: Option<&steam::Hrtf>,
    ) -> Result<Self> {
        let (channel_map, count, decoder) = if let Some(hrtf) = hrtf {
            let mut channel_map = [None; 8];
            channel_map[0] = Some(0);
            channel_map[1] = Some(1);
            let effect = steam::AmbisonicsBinauralEffect::try_new(
                context,
                settings,
                &steam::AmbisonicsBinauralEffectSettings {
                    hrtf: hrtf.clone(),
                    max_order: AMBISONICS_ORDER,
                },
            )?;
            (
                channel_map,
                2,
                WetDecoder::Binaural {
                    effect,
                    hrtf: hrtf.clone(),
                },
            )
        } else {
            let mut channel_map = [None; 8];
            let mut speaker_directions = Vec::new();
            for (slot, direction) in channel_map.iter_mut().zip(layout.directions) {
                if let Some(direction) = direction {
                    *slot = Some(speaker_directions.len());
                    speaker_directions.push(point(vec3(direction.x, 0.0, -direction.y)));
                }
            }
            let count = speaker_directions.len();
            let speaker_layout = match count {
                1 => steam::SpeakerLayout::Mono,
                2 if layout.stereo => steam::SpeakerLayout::Stereo,
                _ => steam::SpeakerLayout::Custom { speaker_directions },
            };
            let panning = steam::AmbisonicsPanningEffect::try_new(
                context,
                settings,
                &steam::AmbisonicsPanningEffectSettings {
                    speaker_layout,
                    max_order: AMBISONICS_ORDER,
                },
            )?;
            (channel_map, count, WetDecoder::Panning(panning))
        };
        let reflection_settings = steam::ReflectionEffectSettings {
            impulse_response_size: (settings.sampling_rate as f32 * IR_DURATION).ceil() as u32,
            num_channels: IR_CHANNELS as u32,
        };
        let reflections = try_sources(|_| {
            Ok(steam::ReflectionEffect::try_new(
                context,
                settings,
                &reflection_settings,
            )?)
        })?;
        let mixer = steam::ReflectionMixer::try_new(context, settings, &reflection_settings)?;
        Ok(Self {
            reflections,
            mixer,
            rotation: steam::AmbisonicsRotationEffect::try_new(
                context,
                settings,
                &steam::AmbisonicsRotationEffectSettings {
                    max_order: AMBISONICS_ORDER,
                },
            )?,
            decoder,
            params: std::array::from_fn(|_| None),
            inputs: std::array::from_fn(|_| vec![0.0; BLOCK]),
            scratch: vec![0.0; IR_CHANNELS * BLOCK],
            field: vec![0.0; IR_CHANNELS * BLOCK],
            rotated: vec![0.0; IR_CHANNELS * BLOCK],
            speakers: vec![0.0; 8 * BLOCK],
            channel_map,
            count,
            cursor: 0,
        })
    }

    pub(super) fn reset(&mut self) {
        self.params = std::array::from_fn(|_| None);
        for reflection in &mut self.reflections {
            reflection.reset();
        }
        self.mixer.reset();
        self.rotation.reset();
        match &mut self.decoder {
            WetDecoder::Panning(panning) => panning.reset(),
            WetDecoder::Binaural { effect, .. } => effect.reset(),
        }
        for input in &mut self.inputs {
            input.fill(0.0);
        }
        self.speakers.fill(0.0);
        self.cursor = 0;
    }

    pub(super) fn set_params(&mut self, paths: ReflectionPaths) {
        for (slot, params) in self.params.iter_mut().zip(paths) {
            *slot = Some(params);
        }
    }

    pub(super) fn sample(
        &mut self,
        inputs: [f32; SOURCES],
        listener: steam::CoordinateSystem,
        output: &mut [f32; 8],
    ) {
        for (value, channel) in output.iter_mut().zip(self.channel_map) {
            if let Some(channel) = channel {
                *value += REFLECTION_GAIN * self.speakers[channel * BLOCK + self.cursor];
            }
        }
        for (buffer, value) in self.inputs.iter_mut().zip(inputs) {
            buffer[self.cursor] = value;
        }
        self.cursor += 1;
        if self.cursor == BLOCK {
            self.cursor = 0;
            if self.render_block(listener).is_err() {
                self.speakers.fill(0.0);
            }
        }
    }

    fn render_block(&mut self, orientation: steam::CoordinateSystem) -> Result<()> {
        let mut active_params = None;
        for i in 0..SOURCES {
            if let Some(params) = &self.params[i] {
                let input = steam::AudioBufferRef::try_new(&self.inputs[i], 1)?;
                let mut scratch =
                    steam::AudioBufferMut::try_new(&mut self.scratch, IR_CHANNELS)?;
                self.reflections[i].apply_into_mixer(params, &input, &mut scratch, &self.mixer)?;
                active_params.get_or_insert(params);
            }
        }
        let Some(params) = active_params else {
            self.speakers.fill(0.0);
            return Ok(());
        };
        self.mixer.apply(
            params,
            &mut steam::AudioBufferMut::try_new(&mut self.field, IR_CHANNELS)?,
        )?;
        let field = steam::AudioBufferRef::try_new(&self.field, IR_CHANNELS)?;
        self.rotation.apply(
            &steam::AmbisonicsRotationEffectParams {
                orientation,
                order: AMBISONICS_ORDER,
            },
            &field,
            &mut steam::AudioBufferMut::try_new(&mut self.rotated, IR_CHANNELS)?,
        )?;
        let rotated = steam::AudioBufferRef::try_new(&self.rotated, IR_CHANNELS)?;
        let mut speakers = steam::AudioBufferMut::try_new(
            &mut self.speakers[..self.count * BLOCK],
            self.count,
        )?;
        match &mut self.decoder {
            WetDecoder::Panning(panning) => {
                panning.apply(
                    &steam::AmbisonicsPanningEffectParams {
                        order: AMBISONICS_ORDER,
                    },
                    &rotated,
                    &mut speakers,
                )?;
            }
            WetDecoder::Binaural { effect, hrtf } => {
                effect.apply(
                    &steam::AmbisonicsBinauralEffectParams {
                        hrtf: hrtf.clone(),
                        order: AMBISONICS_ORDER,
                    },
                    &rotated,
                    &mut speakers,
                )?;
            }
        }
        Ok(())
    }
}

pub(super) fn async_convolution_enabled(speaker_count: usize) -> bool {
    if speaker_count > 8 {
        return true;
    }
    matches!(
        std::env::var("CMR2_ASYNC_CONVOLUTION").ok().as_deref(),
        Some("1" | "true" | "TRUE" | "on" | "ON")
    )
}

struct AsyncWetJob {
    inputs: [[f32; BLOCK]; SOURCES],
    listener: steam::CoordinateSystem,
    epoch: u64,
}

struct AsyncWetState {
    pending_job: Option<AsyncWetJob>,
    pending_params: Option<(u64, ReflectionPaths)>,
    completed_epoch: Option<u64>,
    /// Pre-allocated double-buffer swapped with `wet.speakers` (worker) and
    /// `self.output` (audio thread) so neither thread allocates or frees.
    completed_buf: Vec<f32>,
    stop: bool,
}

pub(super) struct AsyncWetBus {
    channel_map: [Option<usize>; 8],
    count: usize,
    inputs: [[f32; BLOCK]; SOURCES],
    output: Vec<f32>,
    cursor: usize,
    epoch: u64,
    reset_epoch: Arc<AtomicU64>,
    shared: Arc<(Mutex<AsyncWetState>, Condvar)>,
    task: Option<JoinHandle<()>>,
}

impl AsyncWetBus {
    pub(super) fn start(mut wet: WetBus) -> Result<Self> {
        let channel_map = wet.channel_map;
        let count = wet.count;
        let reset_epoch = Arc::new(AtomicU64::new(0));
        let worker_reset_epoch = reset_epoch.clone();
        let shared = Arc::new((
            Mutex::new(AsyncWetState {
                pending_job: None,
                pending_params: None,
                completed_epoch: None,
                completed_buf: vec![0.0; 8 * BLOCK],
                stop: false,
            }),
            Condvar::new(),
        ));
        let worker_shared = shared.clone();
        let task = thread::Builder::new()
            .name("cmr2-wet-dsp".into())
            .spawn(move || {
                let (lock, cvar) = &*worker_shared;
                let mut applied_reset = 0_u64;
                loop {
                    let (job, params, reset_to) = {
                        let mut state = lock.lock().unwrap_or_else(|e| e.into_inner());
                        loop {
                            let target_reset = worker_reset_epoch.load(Ordering::Acquire);
                            if state.stop
                                || state.pending_job.is_some()
                                || state.pending_params.is_some()
                                || target_reset != applied_reset
                            {
                                break;
                            }
                            state = cvar.wait(state).unwrap_or_else(|e| e.into_inner());
                        }
                        if state.stop {
                            break;
                        }
                        let target_reset = worker_reset_epoch.load(Ordering::Acquire);
                        let reset_to = (target_reset != applied_reset).then_some(target_reset);
                        let params = state.pending_params.take();
                        let job = state.pending_job.take();
                        (job, params, reset_to)
                    };
                    if let Some(epoch) = reset_to {
                        wet.reset();
                        applied_reset = epoch;
                    }
                    if let Some((epoch, paths)) = params
                        && epoch == applied_reset
                    {
                        wet.set_params(paths);
                    }
                    if let Some(job) = job
                        && job.epoch == applied_reset
                        && worker_reset_epoch.load(Ordering::Acquire) == job.epoch
                    {
                        for (dst, src) in wet.inputs.iter_mut().zip(job.inputs) {
                            dst.copy_from_slice(&src);
                        }
                        if wet.render_block(job.listener).is_err() {
                            wet.speakers.fill(0.0);
                        }
                        let mut state = lock.lock().unwrap_or_else(|e| e.into_inner());
                        if worker_reset_epoch.load(Ordering::Acquire) == job.epoch {
                            std::mem::swap(&mut state.completed_buf, &mut wet.speakers);
                            state.completed_epoch = Some(job.epoch);
                        }
                    }
                }
            })?;
        Ok(Self {
            channel_map,
            count,
            inputs: [[0.0; BLOCK]; SOURCES],
            output: vec![0.0; 8 * BLOCK],
            cursor: 0,
            epoch: 0,
            reset_epoch,
            shared,
            task: Some(task),
        })
    }

    pub(super) fn reset(&mut self) {
        self.epoch = self.epoch.wrapping_add(1);
        self.reset_epoch.store(self.epoch, Ordering::Release);
        for input in &mut self.inputs {
            input.fill(0.0);
        }
        self.output.fill(0.0);
        self.cursor = 0;
        let (lock, cvar) = &*self.shared;
        // Never block the real-time audio thread; the worker also observes `reset_epoch`.
        if let Ok(mut state) = lock.try_lock() {
            state.pending_job = None;
            state.pending_params = None;
            state.completed_epoch = None;
            cvar.notify_one();
        }
    }

    pub(super) fn set_params(&mut self, paths: ReflectionPaths) {
        let (lock, cvar) = &*self.shared;
        if let Ok(mut state) = lock.try_lock() {
            state.pending_params = Some((self.epoch, paths));
            cvar.notify_one();
        }
    }

    pub(super) fn sample(
        &mut self,
        inputs: [f32; SOURCES],
        listener: steam::CoordinateSystem,
        output: &mut [f32; 8],
    ) {
        for (value, channel) in output.iter_mut().zip(self.channel_map) {
            if let Some(channel) = channel {
                *value += REFLECTION_GAIN * self.output[channel * BLOCK + self.cursor];
            }
        }
        for (buffer, value) in self.inputs.iter_mut().zip(inputs) {
            buffer[self.cursor] = value;
        }
        self.cursor += 1;
        if self.cursor == BLOCK {
            self.cursor = 0;
            let (lock, cvar) = &*self.shared;
            if let Ok(mut state) = lock.try_lock() {
                if let Some(epoch) = state.completed_epoch.take() {
                    if epoch == self.epoch {
                        std::mem::swap(&mut self.output, &mut state.completed_buf);
                    } else {
                        self.output.fill(0.0);
                    }
                }
                state.pending_job = Some(AsyncWetJob {
                    inputs: self.inputs,
                    listener,
                    epoch: self.epoch,
                });
                cvar.notify_one();
            }
        }
    }
    #[cfg(test)]
    pub(super) fn wait_idle(&self, timeout: std::time::Duration) {
        let deadline = std::time::Instant::now() + timeout;
        while std::time::Instant::now() < deadline {
            if let Ok(state) = self.shared.0.try_lock()
                && state.pending_job.is_none()
            {
                break;
            }
            thread::yield_now();
        }
    }
}

impl Drop for AsyncWetBus {
    fn drop(&mut self) {
        let (lock, cvar) = &*self.shared;
        if let Ok(mut state) = lock.lock() {
            state.stop = true;
            cvar.notify_one();
        }
        if let Some(task) = self.task.take() {
            let _ = task.join();
        }
    }
}

pub(super) enum WetProcessor {
    Sync(Box<WetBus>),
    Async(AsyncWetBus),
}

impl WetProcessor {
    pub(super) fn count(&self) -> usize {
        match self {
            Self::Sync(wet) => wet.count,
            Self::Async(wet) => wet.count,
        }
    }

    pub(super) fn reset(&mut self) {
        match self {
            Self::Sync(wet) => wet.reset(),
            Self::Async(wet) => wet.reset(),
        }
    }

    pub(super) fn set_params(&mut self, paths: ReflectionPaths) {
        match self {
            Self::Sync(wet) => wet.set_params(paths),
            Self::Async(wet) => wet.set_params(paths),
        }
    }

    pub(super) fn sample(
        &mut self,
        inputs: [f32; SOURCES],
        listener: steam::CoordinateSystem,
        output: &mut [f32; 8],
    ) {
        match self {
            Self::Sync(wet) => wet.sample(inputs, listener, output),
            Self::Async(wet) => wet.sample(inputs, listener, output),
        }
    }
}
