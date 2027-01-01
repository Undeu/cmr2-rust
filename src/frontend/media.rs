use std::{
    env,
    io::{self, Read},
    path::{Path, PathBuf},
    process::{Child, Command, Stdio},
    sync::mpsc::{Receiver, TryRecvError, sync_channel},
    thread,
    time::Duration,
};

#[cfg(windows)]
use std::os::windows::process::CommandExt;

use crate::gfx::{
    BLACK, FilterMode, Rect, Texture2D, WHITE, clear_background, get_time, next_frame,
    screen_height, screen_width,
};
use rodio::{
    Decoder, OutputStream, OutputStreamHandle, Sink, Source,
    cpal::traits::{DeviceTrait, HostTrait},
};

use super::assets::draw_sprite;
use super::copilot_dsp::CopilotHeadsetSource;
use crate::{Result, u32_at};

struct PrimedSource<S>
where
    S: Source,
    S::Item: rodio::Sample,
{
    first: Option<S::Item>,
    inner: S,
}

impl<S> PrimedSource<S>
where
    S: Source,
    S::Item: rodio::Sample,
{
    fn new(mut inner: S) -> Self {
        // Pull once so SourcesQueueOutput advances past rodio's placeholder Empty
        // (1 ch, 48 kHz) before UniformSourceIterator inspects the format.
        let first = inner.next();
        Self { first, inner }
    }
}

impl<S> Iterator for PrimedSource<S>
where
    S: Source,
    S::Item: rodio::Sample,
{
    type Item = S::Item;

    #[inline]
    fn next(&mut self) -> Option<S::Item> {
        self.first.take().or_else(|| self.inner.next())
    }

    #[inline]
    fn size_hint(&self) -> (usize, Option<usize>) {
        let extra = usize::from(self.first.is_some());
        let (min, max) = self.inner.size_hint();
        (min.saturating_add(extra), max.map(|m| m.saturating_add(extra)))
    }
}

impl<S> Source for PrimedSource<S>
where
    S: Source,
    S::Item: rodio::Sample,
{
    #[inline]
    fn current_frame_len(&self) -> Option<usize> {
        let extra = usize::from(self.first.is_some());
        self.inner
            .current_frame_len()
            .map(|len| len.saturating_add(extra))
    }

    #[inline]
    fn channels(&self) -> u16 {
        self.inner.channels()
    }

    #[inline]
    fn sample_rate(&self) -> u32 {
        self.inner.sample_rate()
    }

    #[inline]
    fn total_duration(&self) -> Option<Duration> {
        self.inner.total_duration()
    }
}

fn open_output_stream() -> Option<(OutputStream, OutputStreamHandle, u32)> {
    let host = rodio::cpal::default_host();
    if let Some(device) = host.default_output_device()
        && let Ok(config) = device.default_output_config()
    {
        let sample_rate = config.sample_rate().0;
        if let Ok((stream, handle)) = OutputStream::try_from_device_config(&device, config) {
            return Some((stream, handle, sample_rate));
        }
    }
    if let Ok(devices) = host.output_devices() {
        for device in devices {
            if let Ok(config) = device.default_output_config() {
                let sample_rate = config.sample_rate().0;
                if let Ok((stream, handle)) = OutputStream::try_from_device_config(&device, config)
                {
                    return Some((stream, handle, sample_rate));
                }
            }
        }
    }
    OutputStream::try_default()
        .ok()
        .map(|(stream, handle)| (stream, handle, 48_000))
}

pub struct Media {
    ffmpeg: Option<PathBuf>,
    output: Option<(OutputStream, OutputStreamHandle, u32)>,
}

impl Media {
    pub fn new() -> Self {
        if cfg!(feature = "demo") {
            return Self {
                ffmpeg: None,
                output: open_output_stream(),
            };
        }
        let exe = if cfg!(windows) {
            "ffmpeg.exe"
        } else {
            "ffmpeg"
        };
        let exe_dir = crate::storage::exe_dir();
        let beside_exe = exe_dir.as_deref().and_then(|dir| {
            [dir.join(exe), dir.join("tools").join(exe)]
                .into_iter()
                .find(|path| path.is_file())
        });
        let path = env::var_os("PATH").and_then(|paths| {
            env::split_paths(&paths)
                .map(|dir| dir.join(exe))
                .find(|path| path.is_file())
        });
        let dev_tool_dir = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("target/frontend-tools/imageio_ffmpeg/binaries");
        let local = std::fs::read_dir(dev_tool_dir).ok().and_then(|files| {
            files
                .filter_map(|file| file.ok().map(|f| f.path()))
                .find(|path| {
                    path.file_name()
                        .is_some_and(|name| name.to_string_lossy().starts_with("ffmpeg-"))
                        && path.is_file()
                })
        });
        Self {
            ffmpeg: env::var_os("CMR2_FFMPEG")
                .map(PathBuf::from)
                .or(beside_exe)
                .or(path)
                .or(local),
            output: open_output_stream(),
        }
    }

    pub fn play(&self, bytes: Vec<u8>, volume: f32, looped: bool) -> Option<Sink> {
        let (_, output, _) = self.output.as_ref()?;
        let sink = Sink::try_new(output).ok()?;
        let source = Decoder::new(io::Cursor::new(bytes)).ok()?;
        sink.set_volume(volume);
        if looped {
            sink.append(source.repeat_infinite());
        } else {
            sink.append(source);
        }
        Some(sink)
    }

    #[allow(dead_code)]
    pub fn sequence(
        &self,
        samples: impl IntoIterator<Item = Vec<u8>>,
        volume: f32,
    ) -> Option<Sink> {
        let (_, output, _) = self.output.as_ref()?;
        let sink = Sink::try_new(output).ok()?;
        sink.set_volume(volume);
        self.append(&sink, samples);
        Some(sink)
    }

    #[allow(dead_code)]
    pub fn append(&self, sink: &Sink, samples: impl IntoIterator<Item = Vec<u8>>) {
        for bytes in samples {
            if let Ok(sample) = Decoder::new(io::Cursor::new(bytes)) {
                sink.append(sample);
            }
        }
    }

    fn start_copilot_sink(
        &self,
        samples: impl IntoIterator<Item = Vec<u8>>,
        volume: f32,
    ) -> Option<Sink> {
        let (_, output, out_sr) = self.output.as_ref()?;
        let (sink, queue_rx) = Sink::new_idle();
        sink.set_volume(volume);
        let mut appended = false;
        for bytes in samples {
            if let Ok(source) = Decoder::new(io::Cursor::new(bytes)) {
                sink.append(CopilotHeadsetSource::new_with_output_rate(
                    source.convert_samples::<f32>(),
                    *out_sr,
                ));
                appended = true;
            }
        }
        if !appended {
            return None;
        }
        output.play_raw(PrimedSource::new(queue_rx)).ok()?;
        Some(sink)
    }

    pub fn play_copilot(&self, bytes: Vec<u8>, volume: f32) -> Option<Sink> {
        self.start_copilot_sink([bytes], volume)
    }

    pub fn sequence_copilot(
        &self,
        samples: impl IntoIterator<Item = Vec<u8>>,
        volume: f32,
    ) -> Option<Sink> {
        self.start_copilot_sink(samples, volume)
    }

    pub fn append_copilot(&self, sink: &Sink, samples: impl IntoIterator<Item = Vec<u8>>) {
        let out_sr = self.output.as_ref().map_or(0, |(_, _, sr)| *sr);
        for bytes in samples {
            if let Ok(sample) = Decoder::new(io::Cursor::new(bytes)) {
                sink.append(CopilotHeadsetSource::new_with_output_rate(
                    sample.convert_samples::<f32>(),
                    out_sr,
                ));
            }
        }
    }

    fn command(&self, path: &Path) -> Result<Command> {
        let exe = self
            .ffmpeg
            .as_ref()
            .ok_or("FFmpeg introuvable (PATH ou CMR2_FFMPEG)")?;
        let mut cmd = Command::new(exe);
        #[cfg(windows)]
        cmd.creation_flags(0x08000000); // CREATE_NO_WINDOW
        cmd.args(["-nostdin", "-v", "error", "-i"])
            .arg(path)
            .stderr(Stdio::null());
        Ok(cmd)
    }

    pub fn audio(&self, path: &Path) -> Result<Receiver<io::Result<Vec<u8>>>> {
        if path
            .extension()
            .is_some_and(|ext| ext.eq_ignore_ascii_case("adp"))
        {
            let path = path.to_path_buf();
            let (send, recv) = sync_channel(1);
            thread::spawn(move || {
                let decoded = std::fs::read(&path).and_then(|bytes| decode_ms_adpcm_wav(&bytes));
                let _ = send.send(decoded);
            });
            return Ok(recv);
        }
        let (recv, child) = self.audio_track(path, 0)?;
        let (send, out_recv) = sync_channel(1);
        thread::spawn(move || {
            let _child = child;
            if let Ok(result) = recv.recv() {
                let _ = send.send(result);
            }
        });
        Ok(out_recv)
    }

    fn audio_track(
        &self,
        path: &Path,
        track: usize,
    ) -> Result<(Receiver<io::Result<Vec<u8>>>, DecodeChild)> {
        let mut cmd = self.command(path)?;
        cmd.args(["-map", &format!("0:a:{track}")]);
        cmd.args([
            "-vn",
            "-ac",
            "2",
            "-ar",
            "44100",
            "-c:a",
            "pcm_s16le",
            "-f",
            "s16le",
            "pipe:1",
        ]);
        let mut child = DecodeChild(cmd.stdout(Stdio::piped()).spawn()?);
        let mut stdout = child.0.stdout.take().ok_or("Flux audio indisponible")?;
        let (send, recv) = sync_channel(1);
        thread::spawn(move || {
            let mut pcm = Vec::new();
            let result = stdout.read_to_end(&mut pcm).and_then(|_| {
                if pcm.is_empty() {
                    return Err(io::Error::other("Flux audio indisponible"));
                }
                Ok(wave(pcm))
            });
            let _ = send.send(result);
        });
        Ok((recv, child))
    }

    pub async fn video(
        &self,
        path: &Path,
        audio_track: usize,
        volume: f32,
        mut skip: impl FnMut() -> bool,
    ) -> Result<()> {
        let mut file = std::fs::File::open(path)?;
        let mut header = [0; 32];
        file.read_exact(&mut header)?;
        if &header[..3] != b"BIK" {
            return Err("Signature Bink inconnue".into());
        }
        let width = u16::try_from(u32_at(&header, 20)?)?;
        let height = u16::try_from(u32_at(&header, 24)?)?;
        let frames = u32_at(&header, 8)?;
        let rate = u32_at(&header, 28)?;
        let mut denominator = [0; 4];
        file.read_exact(&mut denominator)?;
        let denominator = u32::from_le_bytes(denominator);
        if width == 0
            || height == 0
            || width > 1920
            || height > 1080
            || frames == 0
            || rate == 0
            || denominator == 0
        {
            return Err("Dimensions ou cadence Bink invalide".into());
        }

        let mut child = DecodeChild(
            self.command(path)?
                .args([
                    "-an", "-threads", "1", "-f", "rawvideo", "-pix_fmt", "rgba", "pipe:1",
                ])
                .stdout(Stdio::piped())
                .spawn()?,
        );
        let mut stdout = child.0.stdout.take().ok_or("Flux vidéo indisponible")?;
        let (send, queue) = sync_channel(3);
        thread::spawn(move || {
            let bytes = usize::from(width) * usize::from(height) * 4;
            for _ in 0..frames {
                let mut frame = vec![0; bytes];
                if stdout.read_exact(&mut frame).is_err() || send.send(frame).is_err() {
                    break;
                }
            }
        });
        let audio_task = if volume > 0.0 {
            self.audio_track(path, audio_track).ok()
        } else {
            None
        };
        let audio = audio_task.as_ref().map(|(recv, _)| recv);
        let mut audio_bytes = None;
        let mut first = None;
        // Start the clock when the decoder and the audio are ready.
        let waiting_since = get_time();
        let mut audio_ready = audio.is_none();
        while first.is_none() || !audio_ready {
            if skip() {
                return Ok(());
            }
            if first.is_none() {
                match queue.try_recv() {
                    Ok(frame) => first = Some(frame),
                    Err(TryRecvError::Disconnected) => {
                        return Err("Décodage vidéo impossible".into());
                    }
                    Err(TryRecvError::Empty) => {}
                }
            }
            if !audio_ready && let Some(audio) = audio {
                match audio.try_recv() {
                    Ok(Ok(bytes)) => {
                        audio_bytes = Some(bytes);
                        audio_ready = true;
                    }
                    Ok(Err(_)) | Err(TryRecvError::Disconnected) => audio_ready = true,
                    Err(TryRecvError::Empty) => {}
                }
            }
            if get_time() - waiting_since > 5.0 {
                if first.is_none() {
                    return Err("Délai de décodage Bink dépassé".into());
                }
                audio_ready = true;
            }
            clear_background(BLACK);
            next_frame().await;
        }
        drop(audio_task);
        let first_frame = first.ok_or("Flux vidéo vide")?;
        let texture = Texture2D::from_rgba8(width, height, &first_frame);
        texture.set_filter(FilterMode::Linear);
        let start = get_time();
        let hz = f64::from(rate) / f64::from(denominator);
        let _sound = audio_bytes.and_then(|bytes| self.play(bytes, volume, false));
        let mut displayed = 0;
        while !skip() {
            let wanted = ((get_time() - start) * hz) as u32;
            if wanted >= frames {
                break;
            }
            let mut latest = None;
            while displayed < wanted {
                match queue.try_recv() {
                    Ok(frame) => {
                        latest = Some(frame);
                        displayed += 1;
                    }
                    Err(_) => break,
                }
            }
            if let Some(pixels) = latest {
                texture.update_from_bytes(u32::from(width), u32::from(height), &pixels);
            }
            clear_background(BLACK);
            let w = f32::from(width);
            let h = f32::from(height);
            let scale = (screen_width() / w).min(screen_height() / h);
            draw_sprite(
                &texture,
                Rect::new(
                    (screen_width() - w * scale) / 2.0,
                    (screen_height() - h * scale) / 2.0,
                    w * scale,
                    h * scale,
                ),
                WHITE,
            );
            next_frame().await;
        }
        Ok(())
    }
}

struct DecodeChild(Child);

impl Drop for DecodeChild {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

fn wave(pcm: Vec<u8>) -> Vec<u8> {
    cmr2_formats::adpcm::wrap_pcm_wav(&pcm, 2, 44100)
}

/// Native Rust decoder for RIFF/WAVE Microsoft ADPCM (`wFormatTag = 0x0002`, 4-bit, mono/stereo),
/// delegated to the pure `cmr2-formats` workspace crate.
pub(crate) fn decode_ms_adpcm_wav(bytes: &[u8]) -> io::Result<Vec<u8>> {
    cmr2_formats::adpcm::decode_ms_adpcm_wav(bytes)
        .map_err(|err| io::Error::new(io::ErrorKind::InvalidData, err.to_string()))
}

pub fn poll_audio(pending: &mut Option<Receiver<io::Result<Vec<u8>>>>) -> Option<Vec<u8>> {
    let result = pending.as_ref()?.try_recv();
    if matches!(result, Err(TryRecvError::Empty)) {
        return None;
    }
    *pending = None;
    result.ok()?.ok()
}

#[cfg(test)]
mod tests {
    use super::*;
    use rodio::{buffer::SamplesBuffer, dynamic_mixer};

    fn sine_mono(freq_hz: f32, amp: f32, sample_rate: u32, frames: usize) -> SamplesBuffer<f32> {
        let data: Vec<f32> = (0..frames)
            .map(|n| amp * (std::f32::consts::TAU * freq_hz * n as f32 / sample_rate as f32).sin())
            .collect();
        SamplesBuffer::new(1, sample_rate, data)
    }

    #[test]
    fn primed_copilot_sink_is_smooth_across_mixer_chunk_boundaries() {
        let in_sr = 11_025_u32;
        let out_sr = 48_000_u32;
        let in_frames = in_sr as usize; // 1.0 s -> 48,000 stereo frames (96,000 samples)

        let (mixer_tx, mut mixer_rx) = dynamic_mixer::mixer::<f32>(2, out_sr);
        let (sink, queue_rx) = Sink::new_idle();
        sink.set_volume(1.0);
        sink.append(CopilotHeadsetSource::new_with_output_rate(
            sine_mono(1000.0, 0.5, in_sr, in_frames),
            out_sr,
        ));
        let primed = PrimedSource::new(queue_rx);
        assert_eq!(primed.channels(), 2);
        assert_eq!(primed.sample_rate(), out_sr);
        mixer_tx.add(primed);

        let expected_out_frames = 48_000usize;
        let max_samples = expected_out_frames * 2;
        let mut out = Vec::with_capacity(max_samples);
        for _ in 0..max_samples {
            out.push(mixer_rx.next().expect("mixer ended prematurely"));
        }
        assert!(out.iter().all(|s| s.is_finite()));

        // Verify no attack channel-swap (L0,L0,R0,R0...) in the first 1,024 samples.
        let mut l = Vec::with_capacity(expected_out_frames);
        let mut r = Vec::with_capacity(expected_out_frames);
        for pair in out.chunks_exact(2) {
            l.push(pair[0]);
            r.push(pair[1]);
        }
        let attack_lr_diff: f32 = l[..512]
            .iter()
            .zip(r[..512].iter())
            .map(|(a, b)| (a - b).abs())
            .fold(0.0_f32, f32::max);
        assert!(
            attack_lr_diff > 0.005,
            "expected genuine stereo phase difference in attack, got {attack_lr_diff}"
        );

        // Verify smooth derivatives across the full 48,000-frame stream
        // (catches both 512-sample and 32,768-sample boundary discontinuities).
        for (name, ch) in [("L", &l), ("R", &r)] {
            let max_dx = ch
                .windows(2)
                .map(|w| (w[1] - w[0]).abs())
                .fold(0.0_f32, f32::max);
            let max_ddx = ch
                .windows(3)
                .map(|w| (w[2] - 2.0 * w[1] + w[0]).abs())
                .fold(0.0_f32, f32::max);
            assert!(
                max_dx < 0.09,
                "channel {name} max |dx|={max_dx:.5} indicates discontinuity"
            );
            assert!(
                max_ddx < 0.03,
                "channel {name} max |ddx|={max_ddx:.5} indicates discontinuity"
            );
        }
    }

    #[test]
    fn primed_copilot_sink_handles_two_consecutive_words_smoothly() {
        let in_sr = 11_025_u32;
        let out_sr = 48_000_u32;
        let word_frames = 3_000usize;
        let taper = 110usize; // ~10 ms raised-cosine envelope matching real speech endpoints
        let word_buf = |freq_hz: f32| {
            let data: Vec<f32> = (0..word_frames)
                .map(|n| {
                    let s =
                        0.45 * (std::f32::consts::TAU * freq_hz * n as f32 / in_sr as f32).sin();
                    let env = if n < taper {
                        0.5 * (1.0 - (std::f32::consts::PI * n as f32 / taper as f32).cos())
                    } else if n >= word_frames - taper {
                        let k = word_frames - 1 - n;
                        0.5 * (1.0 - (std::f32::consts::PI * k as f32 / taper as f32).cos())
                    } else {
                        1.0
                    };
                    s * env
                })
                .collect();
            SamplesBuffer::new(1, in_sr, data)
        };
        let tail_frames = (out_sr as f32 * 0.003).round().max(1.0) as usize;
        let expected_word_out_frames =
            ((word_frames as u64 * out_sr as u64 + in_sr as u64 / 2) / in_sr as u64) as usize;
        let expected_total_frames = (expected_word_out_frames + tail_frames) * 2;

        let (mixer_tx, mut mixer_rx) = dynamic_mixer::mixer::<f32>(2, out_sr);
        let (sink, queue_rx) = Sink::new_idle();
        sink.set_volume(1.0);
        sink.append(CopilotHeadsetSource::new_with_output_rate(
            word_buf(800.0),
            out_sr,
        ));
        sink.append(CopilotHeadsetSource::new_with_output_rate(
            word_buf(1100.0),
            out_sr,
        ));
        let primed = PrimedSource::new(queue_rx);
        mixer_tx.add(primed);

        let mut out = Vec::with_capacity(expected_total_frames * 2);
        for _ in 0..(expected_total_frames * 2) {
            out.push(mixer_rx.next().expect("mixer ended prematurely during 2-word sequence"));
        }
        assert!(out.iter().all(|s| s.is_finite()));

        let l: Vec<f32> = out.iter().step_by(2).copied().collect();
        let r: Vec<f32> = out.iter().skip(1).step_by(2).copied().collect();
        for (name, ch) in [("L", &l), ("R", &r)] {
            let max_dx = ch
                .windows(2)
                .map(|w| (w[1] - w[0]).abs())
                .fold(0.0_f32, f32::max);
            let max_ddx = ch
                .windows(3)
                .map(|w| (w[2] - 2.0 * w[1] + w[0]).abs())
                .fold(0.0_f32, f32::max);
            assert!(
                max_dx < 0.09,
                "2-word channel {name} max |dx|={max_dx:.5} indicates click"
            );
            assert!(
                max_ddx < 0.03,
                "2-word channel {name} max |ddx|={max_ddx:.5} indicates click"
            );
        }
    }
}
