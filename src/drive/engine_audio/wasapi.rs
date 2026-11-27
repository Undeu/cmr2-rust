use std::{
    mem::size_of,
    sync::{Arc, mpsc::SyncSender},
    thread,
};

use windows::Win32::{
    Foundation::{CloseHandle, HANDLE, WAIT_OBJECT_0, WAIT_TIMEOUT},
    Media::{
        Audio::{
            AUDCLNT_SHAREMODE_SHARED, AUDCLNT_STREAMFLAGS_EVENTCALLBACK, IAudioClient,
            IAudioRenderClient, IMMDeviceEnumerator, MMDeviceEnumerator, WAVEFORMATEX,
            WAVEFORMATEXTENSIBLE, eConsole, eRender,
        },
        KernelStreaming::{KSDATAFORMAT_SUBTYPE_PCM, WAVE_FORMAT_EXTENSIBLE},
        Multimedia::KSDATAFORMAT_SUBTYPE_IEEE_FLOAT,
    },
    System::{
        Com::{
            CLSCTX_ALL, COINIT_APARTMENTTHREADED, CoCreateInstance, CoInitializeEx, CoTaskMemFree,
            CoUninitialize,
        },
        Threading::{CreateEventW, WaitForSingleObject},
    },
};

use super::{AudioTarget, DriveMixer, Renderer, Result, spatial::speaker_order};

pub(super) struct Stream {
    _shutdown: std::sync::mpsc::Sender<()>,
}

impl Stream {
    pub fn start(mixer: DriveMixer, target: Arc<AudioTarget>, exhaust_pan: f32) -> Result<Self> {
        let (ready, status) = std::sync::mpsc::sync_channel(1);
        let (shutdown, stopped) = std::sync::mpsc::channel();
        thread::Builder::new()
            .name("cmr2-wasapi".to_owned())
            .spawn(move || {
                if let Err(error) = run(mixer, &target, exhaust_pan, &ready, &stopped)
                    && ready.try_send(Err(error.to_string())).is_err()
                {
                    eprintln!("Sortie audio WASAPI : {error}");
                }
            })?;
        status
            .recv()?
            .map_err(|error| -> Box<dyn std::error::Error> { error.into() })?;
        Ok(Self {
            _shutdown: shutdown,
        })
    }
}

struct ComApartment;

impl Drop for ComApartment {
    fn drop(&mut self) {
        // All interfaces created on this audio thread have already been dropped.
        unsafe { CoUninitialize() };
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

fn run(
    mixer: DriveMixer,
    target: &AudioTarget,
    exhaust_pan: f32,
    ready: &SyncSender<std::result::Result<(), String>>,
    stopped: &std::sync::mpsc::Receiver<()>,
) -> Result<()> {
    // Create and use the COM objects on the same thread.
    unsafe { CoInitializeEx(None, COINIT_APARTMENTTHREADED).ok()? };
    let _com = ComApartment;
    let event = Event(unsafe { CreateEventW(None, false, false, None)? });
    let devices: IMMDeviceEnumerator =
        unsafe { CoCreateInstance(&MMDeviceEnumerator, None, CLSCTX_ALL)? };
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
    let mut renderer = Renderer::new(mixer, &speakers, exhaust_pan, rate as f32, target);
    // Use the exact format from this endpoint, including the speaker mask.
    unsafe {
        client.Initialize(
            AUDCLNT_SHAREMODE_SHARED,
            AUDCLNT_STREAMFLAGS_EVENTCALLBACK,
            0,
            0,
            format.0,
            None,
        )?;
        client.SetEventHandle(event.0)?;
    }
    let render: IAudioRenderClient = unsafe { client.GetService()? };
    let capacity = unsafe { client.GetBufferSize()? };
    write_frames(&render, &mut renderer, target, capacity, encoding)?;
    unsafe { client.Start()? };
    eprintln!("Audio WASAPI : {channels} canaux à {rate} Hz, masque {mask:#x}");
    ready.send(Ok(()))?;

    while stopped.try_recv() == Err(std::sync::mpsc::TryRecvError::Empty) {
        match unsafe { WaitForSingleObject(event.0, 100) } {
            WAIT_OBJECT_0 => {
                let pending = unsafe { client.GetCurrentPadding()? };
                let available = capacity.saturating_sub(pending);
                if available > 0 {
                    write_frames(&render, &mut renderer, target, available, encoding)?;
                }
            }
            WAIT_TIMEOUT => {}
            _ => return Err(windows::core::Error::from_win32().into()),
        }
    }
    unsafe { client.Stop()? };
    Ok(())
}

fn write_frames(
    output: &IAudioRenderClient,
    renderer: &mut Renderer,
    target: &AudioTarget,
    frames: u32,
    encoding: Encoding,
) -> Result<()> {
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
                let pcm = (f64::from(value) * 2_147_483_648.0) as i32;
                let sample = ((pcm >> padding) << padding).to_le_bytes();
                std::ptr::copy_nonoverlapping(sample[4 - bytes..].as_ptr(), buffer, bytes);
                buffer = buffer.add(bytes);
            }),
        }
        output.ReleaseBuffer(frames, 0)?;
    }
    Ok(())
}
