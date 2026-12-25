use std::{
    mem::size_of,
    sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
        mpsc::SyncSender,
    },
    thread::{self, JoinHandle},
};

use windows::{
    Win32::{
        Foundation::{CloseHandle, HANDLE, WAIT_OBJECT_0, WAIT_TIMEOUT},
        Media::{
            Audio::{
                AUDCLNT_E_DEVICE_INVALIDATED, AUDCLNT_E_ENDPOINT_CREATE_FAILED,
                AUDCLNT_E_SERVICE_NOT_RUNNING, AUDCLNT_SHAREMODE_SHARED,
                AUDCLNT_STREAMFLAGS_EVENTCALLBACK, IAudioClient, IAudioRenderClient,
                IMMDeviceEnumerator, MMDeviceEnumerator, WAVEFORMATEX, WAVEFORMATEXTENSIBLE,
                eConsole, eRender,
            },
            KernelStreaming::{KSDATAFORMAT_SUBTYPE_PCM, WAVE_FORMAT_EXTENSIBLE},
            Multimedia::KSDATAFORMAT_SUBTYPE_IEEE_FLOAT,
        },
        System::{
            Com::{
                CLSCTX_ALL, COINIT_APARTMENTTHREADED, CoCreateInstance, CoInitializeEx,
                CoTaskMemFree, CoUninitialize,
            },
            Threading::{
                AvRevertMmThreadCharacteristics, AvSetMmThreadCharacteristicsW, CreateEventW,
                SetEvent, WaitForMultipleObjects, WaitForSingleObject,
            },
        },
    },
    core::w,
};

use super::{AudioTarget, DriveMixer, Renderer, Result, spatial::speaker_order};

struct StopEvent {
    handle: isize,
    signaled: AtomicBool,
}

impl StopEvent {
    fn new() -> windows::core::Result<Self> {
        let handle = unsafe { CreateEventW(None, true, false, None)? };
        Ok(Self {
            handle: handle.0,
            signaled: AtomicBool::new(false),
        })
    }

    fn handle(&self) -> HANDLE {
        HANDLE(self.handle)
    }

    fn signal(&self) {
        self.signaled.store(true, Ordering::Release);
        unsafe {
            let _ = SetEvent(self.handle());
        }
    }

    fn is_signaled(&self) -> bool {
        self.signaled.load(Ordering::Acquire)
    }
}

impl Drop for StopEvent {
    fn drop(&mut self) {
        unsafe {
            let _ = CloseHandle(self.handle());
        }
    }
}

pub(super) struct Stream {
    stop: Arc<StopEvent>,
    thread: Option<JoinHandle<()>>,
}

impl Stream {
    pub fn start(mixer: DriveMixer, target: Arc<AudioTarget>, exhaust_pan: f32) -> Result<Self> {
        let (ready, status) = std::sync::mpsc::sync_channel(1);
        let stop = Arc::new(StopEvent::new()?);
        let worker_stop = stop.clone();
        let thread = thread::Builder::new()
            .name("cmr2-wasapi".to_owned())
            .spawn(move || {
                if let Err(error) = run(mixer, &target, exhaust_pan, &ready, &worker_stop)
                    && ready.try_send(Err(error.to_string())).is_err()
                {
                    eprintln!("Sortie audio WASAPI : {error}");
                }
            })?;
        status
            .recv()?
            .map_err(|error| -> Box<dyn std::error::Error> { error.into() })?;
        Ok(Self {
            stop,
            thread: Some(thread),
        })
    }
}

impl Drop for Stream {
    fn drop(&mut self) {
        self.stop.signal();
        if let Some(handle) = self.thread.take() {
            let _ = handle.join();
        }
    }
}

struct ComApartment;

impl Drop for ComApartment {
    fn drop(&mut self) {
        // All interfaces created on this audio thread have already been dropped.
        unsafe { CoUninitialize() };
    }
}

struct MmcssGuard(HANDLE);

impl Drop for MmcssGuard {
    fn drop(&mut self) {
        unsafe {
            let _ = AvRevertMmThreadCharacteristics(self.0);
        }
    }
}

struct Event(HANDLE);

impl Drop for Event {
    fn drop(&mut self) {
        unsafe {
            let _ = CloseHandle(self.0);
        }
    }
}

struct MixFormat(*mut WAVEFORMATEX);

impl Drop for MixFormat {
    fn drop(&mut self) {
        unsafe { CoTaskMemFree(Some(self.0.cast())) };
    }
}

#[derive(Clone, Copy)]
enum Encoding {
    Float,
    Pcm { bytes: usize, padding: u16 },
}

struct WasapiDevice {
    client: IAudioClient,
    render: IAudioRenderClient,
    capacity: u32,
    encoding: Encoding,
    speakers: Vec<u32>,
    channels: usize,
    rate: u32,
    mask: u32,
}

fn is_device_invalidated(error: &windows::core::Error) -> bool {
    matches!(
        error.code(),
        AUDCLNT_E_DEVICE_INVALIDATED
            | AUDCLNT_E_ENDPOINT_CREATE_FAILED
            | AUDCLNT_E_SERVICE_NOT_RUNNING
    )
}

fn open_default_device(
    devices: &IMMDeviceEnumerator,
    audio_event: HANDLE,
) -> Result<WasapiDevice> {
    let device = unsafe { devices.GetDefaultAudioEndpoint(eRender, eConsole)? };
    let client: IAudioClient = unsafe { device.Activate(CLSCTX_ALL, None)? };
    let format = MixFormat(unsafe { client.GetMixFormat()? });
    let info = unsafe { *format.0 };
    let bits = info.wBitsPerSample;
    let (mask, kind, valid_bits) = match u32::from(info.wFormatTag) {
        WAVE_FORMAT_EXTENSIBLE
            if usize::from(info.cbSize)
                >= size_of::<WAVEFORMATEXTENSIBLE>() - size_of::<WAVEFORMATEX>() =>
        {
            let extended = unsafe { *format.0.cast::<WAVEFORMATEXTENSIBLE>() };
            (extended.dwChannelMask, extended.SubFormat, unsafe {
                extended.Samples.wValidBitsPerSample
            })
        }
        1 => (0, KSDATAFORMAT_SUBTYPE_PCM, bits),
        3 => (0, KSDATAFORMAT_SUBTYPE_IEEE_FLOAT, bits),
        _ => return Err("format de mixage WASAPI non reconnu".into()),
    };
    let channels = usize::from(info.nChannels);
    let rate = info.nSamplesPerSec;
    if channels == 0
        || rate == 0
        || usize::from(info.nBlockAlign) * 8 != channels * usize::from(bits)
    {
        return Err("format de mixage WASAPI invalide".into());
    }
    let encoding = match (kind, bits) {
        (KSDATAFORMAT_SUBTYPE_IEEE_FLOAT, 32) => Encoding::Float,
        (KSDATAFORMAT_SUBTYPE_PCM, 16 | 24 | 32) => Encoding::Pcm {
            bytes: usize::from(bits / 8),
            padding: 32
                - if valid_bits == 0 {
                    bits
                } else {
                    valid_bits.min(bits)
                },
        },
        _ => {
            return Err(format!("format de mixage WASAPI non pris en charge ({bits} bits)").into());
        }
    };
    let speakers = speaker_order(channels, mask);
    // Use the exact format from this endpoint, including the speaker mask.
    // Request a 25 ms shared buffer (250_000 x 100 ns) for glitch headroom, falling back to 0.
    unsafe {
        if client
            .Initialize(
                AUDCLNT_SHAREMODE_SHARED,
                AUDCLNT_STREAMFLAGS_EVENTCALLBACK,
                250_000,
                0,
                format.0,
                None,
            )
            .is_err()
        {
            client.Initialize(
                AUDCLNT_SHAREMODE_SHARED,
                AUDCLNT_STREAMFLAGS_EVENTCALLBACK,
                0,
                0,
                format.0,
                None,
            )?;
        }
        client.SetEventHandle(audio_event)?;
    }
    let render: IAudioRenderClient = unsafe { client.GetService()? };
    let capacity = unsafe { client.GetBufferSize()? };
    Ok(WasapiDevice {
        client,
        render,
        capacity,
        encoding,
        speakers,
        channels,
        rate,
        mask,
    })
}

fn run(
    mixer: DriveMixer,
    target: &AudioTarget,
    exhaust_pan: f32,
    ready: &SyncSender<std::result::Result<(), String>>,
    stop: &StopEvent,
) -> Result<()> {
    // Create and use the COM objects on the same thread.
    unsafe { CoInitializeEx(None, COINIT_APARTMENTTHREADED).ok()? };
    let _com = ComApartment;
    let mut task_index = 0_u32;
    let _mmcss = unsafe { AvSetMmThreadCharacteristicsW(w!("Pro Audio"), &mut task_index).ok() }
        .map(MmcssGuard);
    let event = Event(unsafe { CreateEventW(None, false, false, None)? });
    let devices: IMMDeviceEnumerator =
        unsafe { CoCreateInstance(&MMDeviceEnumerator, None, CLSCTX_ALL)? };
    let mut dev = open_default_device(&devices, event.0)?;
    let mut renderer = Renderer::new(mixer, &dev.speakers, exhaust_pan, dev.rate as f32, target)?;
    write_frames(&dev.render, &mut renderer, target, dev.capacity, dev.encoding)?;
    unsafe { dev.client.Start()? };
    eprintln!(
        "Audio WASAPI : {} canaux à {} Hz, masque {:#x}",
        dev.channels, dev.rate, dev.mask
    );
    ready.send(Ok(()))?;

    let handles = [event.0, stop.handle()];
    let wait_stop = WAIT_OBJECT_0.0 + 1;
    while !stop.is_signaled() {
        let wait = unsafe { WaitForMultipleObjects(&handles, false, 200) };
        if wait.0 == wait_stop {
            break;
        }
        if wait == WAIT_TIMEOUT {
            continue;
        }
        if wait != WAIT_OBJECT_0 {
            return Err(windows::core::Error::from_win32().into());
        }
        let step_result: windows::core::Result<()> = (|| {
            let pending = unsafe { dev.client.GetCurrentPadding()? };
            let available = dev.capacity.saturating_sub(pending);
            if available > 0 {
                write_frames(&dev.render, &mut renderer, target, available, dev.encoding)?;
            }
            Ok(())
        })();
        if let Err(error) = step_result {
            if !is_device_invalidated(&error) {
                return Err(error.into());
            }
            eprintln!("Périphérique audio WASAPI invalidé, réouverture du périphérique par défaut…");
            let _ = unsafe { dev.client.Stop() };
            drop(dev);
            let reopened = loop {
                if stop.is_signaled() {
                    return Ok(());
                }
                let next = match open_default_device(&devices, event.0) {
                    Ok(next) => next,
                    Err(_) => {
                        let _ = unsafe { WaitForSingleObject(stop.handle(), 250) };
                        continue;
                    }
                };
                renderer.reopen(&next.speakers, exhaust_pan, next.rate as f32, target);
                if write_frames(&next.render, &mut renderer, target, next.capacity, next.encoding)
                    .is_ok()
                    && unsafe { next.client.Start() }.is_ok()
                {
                    break next;
                }
                let _ = unsafe { next.client.Stop() };
                drop(next);
                let _ = unsafe { WaitForSingleObject(stop.handle(), 250) };
            };
            dev = reopened;
            eprintln!(
                "Audio WASAPI rouvert : {} canaux à {} Hz, masque {:#x}",
                dev.channels, dev.rate, dev.mask
            );
        }
    }
    let _ = unsafe { dev.client.Stop() };
    Ok(())
}

fn write_frames(
    output: &IAudioRenderClient,
    renderer: &mut Renderer,
    target: &AudioTarget,
    frames: u32,
    encoding: Encoding,
) -> windows::core::Result<()> {
    // WASAPI owns the interleaved buffer until ReleaseBuffer; the sample type
    // and frame size were checked against the exact format passed to Initialize.
    unsafe {
        let mut buffer = output.GetBuffer(frames)?;
        match encoding {
            Encoding::Float => renderer.render(frames as usize, target, |value| {
                buffer.cast::<f32>().write_unaligned(value);
                buffer = buffer.add(4);
            }),
            Encoding::Pcm { bytes, padding } => renderer.render(frames as usize, target, |value| {
                // PCM valid bits occupy the most significant bits of the sample container.
                let pcm = (f64::from(value.clamp(-1.0, 1.0)) * 2_147_483_647.0) as i32;
                let sample = ((pcm >> padding) << padding).to_le_bytes();
                std::ptr::copy_nonoverlapping(sample[4 - bytes..].as_ptr(), buffer, bytes);
                buffer = buffer.add(bytes);
            }),
        }
        output.ReleaseBuffer(frames, 0)?;
    }
    Ok(())
}
