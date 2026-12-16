use std::{
    env,
    io::{self, Read},
    path::{Path, PathBuf},
    process::{Child, Command, Stdio},
    sync::mpsc::{Receiver, TryRecvError, sync_channel},
    thread,
};

#[cfg(windows)]
use std::os::windows::process::CommandExt;

use crate::gfx::*;
use rodio::{Decoder, OutputStream, OutputStreamHandle, Sink, Source};

use super::assets::draw_sprite;
use crate::{Result, u32_at};

pub struct Media {
    ffmpeg: Option<PathBuf>,
    output: Option<(OutputStream, OutputStreamHandle)>,
}

impl Media {
    pub fn new() -> Self {
        if cfg!(feature = "demo") {
            return Self {
                ffmpeg: None,
                output: OutputStream::try_default().ok(),
            };
        }
        let tool = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("target/frontend-tools/imageio_ffmpeg/binaries");
        let local = std::fs::read_dir(tool).ok().and_then(|files| {
            files
                .filter_map(|file| file.ok().map(|f| f.path()))
                .find(|path| {
                    path.file_name()
                        .is_some_and(|name| name.to_string_lossy().starts_with("ffmpeg-"))
                        && path.is_file()
                })
        });
        let exe = if cfg!(windows) {
            "ffmpeg.exe"
        } else {
            "ffmpeg"
        };
        let path = env::var_os("PATH").and_then(|paths| {
            env::split_paths(&paths)
                .map(|dir| dir.join(exe))
                .find(|path| path.is_file())
        });
        Self {
            ffmpeg: env::var_os("CMR2_FFMPEG")
                .map(PathBuf::from)
                .or(local)
                .or(path),
            output: OutputStream::try_default().ok(),
        }
    }

    pub fn play(&self, bytes: Vec<u8>, volume: f32, looped: bool) -> Option<Sink> {
        let (_, output) = self.output.as_ref()?;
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

    pub fn sequence(
        &self,
        samples: impl IntoIterator<Item = Vec<u8>>,
        volume: f32,
    ) -> Option<Sink> {
        let (_, output) = self.output.as_ref()?;
        let sink = Sink::try_new(output).ok()?;
        sink.set_volume(volume);
        self.append(&sink, samples);
        Some(sink)
    }

    pub fn append(&self, sink: &Sink, samples: impl IntoIterator<Item = Vec<u8>>) {
        for bytes in samples {
            if let Ok(sample) = Decoder::new(io::Cursor::new(bytes)) {
                sink.append(sample);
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
        self.audio_track(path, 0)
    }

    fn audio_track(&self, path: &Path, track: usize) -> Result<Receiver<io::Result<Vec<u8>>>> {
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
        let (send, recv) = sync_channel(1);
        thread::spawn(move || {
            let pcm = cmd.output().and_then(|out| {
                if !out.status.success() || out.stdout.is_empty() {
                    return Err(io::Error::other("Flux audio indisponible"));
                }
                Ok(wave(out.stdout))
            });
            let _ = send.send(pcm);
        });
        Ok(recv)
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
        let audio = if volume > 0.0 {
            self.audio_track(path, audio_track).ok()
        } else {
            None
        };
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
            if !audio_ready && let Some(audio) = &audio {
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
        let texture = Texture2D::from_rgba8(width, height, &first.unwrap());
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
    wave_pcm(pcm, 2, 44100)
}

fn wave_pcm(pcm: Vec<u8>, channels: u16, sample_rate: u32) -> Vec<u8> {
    let size = pcm.len() as u32;
    let block_align = channels * 2;
    let byte_rate = sample_rate * u32::from(block_align);
    let mut wav = Vec::with_capacity(44 + pcm.len());
    wav.extend_from_slice(b"RIFF");
    wav.extend_from_slice(&(size + 36).to_le_bytes());
    wav.extend_from_slice(b"WAVEfmt ");
    wav.extend_from_slice(&16_u32.to_le_bytes());
    wav.extend_from_slice(&1_u16.to_le_bytes());
    wav.extend_from_slice(&channels.to_le_bytes());
    wav.extend_from_slice(&sample_rate.to_le_bytes());
    wav.extend_from_slice(&byte_rate.to_le_bytes());
    wav.extend_from_slice(&block_align.to_le_bytes());
    wav.extend_from_slice(&16_u16.to_le_bytes());
    wav.extend_from_slice(b"data");
    wav.extend_from_slice(&size.to_le_bytes());
    wav.extend(pcm);
    wav
}

const MS_ADPCM_ADAPTATION: [i32; 16] = [
    230, 230, 230, 230, 307, 409, 512, 614, 768, 614, 512, 409, 307, 230, 230, 230,
];

/// Native Rust decoder for RIFF/WAVE Microsoft ADPCM (`wFormatTag = 0x0002`, 4-bit, mono/stereo),
/// used by CMR2 `.adp` music files without spawning `ffmpeg`.
pub(crate) fn decode_ms_adpcm_wav(bytes: &[u8]) -> io::Result<Vec<u8>> {
    if bytes.len() < 12 || &bytes[0..4] != b"RIFF" || &bytes[8..12] != b"WAVE" {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "En-tête RIFF/WAVE invalide",
        ));
    }
    let mut pos = 12usize;
    let mut fmt_chunk: Option<&[u8]> = None;
    let mut data_chunk: Option<&[u8]> = None;
    while pos + 8 <= bytes.len() {
        let id = &bytes[pos..pos + 4];
        let size = u32::from_le_bytes(bytes[pos + 4..pos + 8].try_into().unwrap()) as usize;
        let start = pos + 8;
        let end = start.saturating_add(size).min(bytes.len());
        match id {
            b"fmt " => fmt_chunk = Some(&bytes[start..end]),
            b"data" => data_chunk = Some(&bytes[start..end]),
            _ => {}
        }
        pos = start.saturating_add(size + (size & 1));
    }
    let fmt = fmt_chunk
        .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidData, "Chunk fmt absent"))?;
    let data = data_chunk
        .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidData, "Chunk data absent"))?;
    if fmt.len() < 16 {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "Chunk fmt trop court",
        ));
    }
    let tag = u16::from_le_bytes([fmt[0], fmt[1]]);
    if tag == 1 {
        return Ok(bytes.to_vec());
    }
    let channels = u16::from_le_bytes([fmt[2], fmt[3]]) as usize;
    let sample_rate = u32::from_le_bytes([fmt[4], fmt[5], fmt[6], fmt[7]]);
    let block_align = u16::from_le_bytes([fmt[12], fmt[13]]) as usize;
    let bits = u16::from_le_bytes([fmt[14], fmt[15]]);
    if tag != 2 || bits != 4 || !(1..=2).contains(&channels) || block_align < channels * 7 {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "Format MS ADPCM non supporté",
        ));
    }
    if fmt.len() < 22 {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "Extension fmt MS ADPCM absente",
        ));
    }
    let samples_per_block = u16::from_le_bytes([fmt[18], fmt[19]]) as usize;
    let num_coef = u16::from_le_bytes([fmt[20], fmt[21]]) as usize;
    if fmt.len() < 22 + num_coef * 4 || num_coef == 0 {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "Table de coefficients MS ADPCM invalide",
        ));
    }
    let mut coefs = Vec::with_capacity(num_coef);
    for i in 0..num_coef {
        let off = 22 + i * 4;
        let c1 = i16::from_le_bytes([fmt[off], fmt[off + 1]]) as i32;
        let c2 = i16::from_le_bytes([fmt[off + 2], fmt[off + 3]]) as i32;
        coefs.push((c1, c2));
    }
    let blocks = data.len() / block_align;
    let mut pcm = Vec::with_capacity(blocks * samples_per_block * channels * 2);
    for block in data.chunks_exact(block_align) {
        let mut pred = [0usize; 2];
        let mut delta = [0i32; 2];
        let mut s1 = [0i32; 2];
        let mut s2 = [0i32; 2];
        let mut off = 0usize;
        for ch in 0..channels {
            pred[ch] = usize::from(block[off]).min(num_coef - 1);
            off += 1;
        }
        for ch in 0..channels {
            delta[ch] = i16::from_le_bytes([block[off], block[off + 1]]) as i32;
            off += 2;
        }
        for ch in 0..channels {
            s1[ch] = i16::from_le_bytes([block[off], block[off + 1]]) as i32;
            off += 2;
        }
        for ch in 0..channels {
            s2[ch] = i16::from_le_bytes([block[off], block[off + 1]]) as i32;
            off += 2;
        }
        for ch in 0..channels {
            pcm.extend_from_slice(&(s2[ch] as i16).to_le_bytes());
        }
        for ch in 0..channels {
            pcm.extend_from_slice(&(s1[ch] as i16).to_le_bytes());
        }
        let mut emitted = 2usize;
        let mut ch = 0usize;
        for &byte in &block[off..] {
            for nibble in [(byte >> 4) & 0x0f, byte & 0x0f] {
                if emitted >= samples_per_block {
                    break;
                }
                let signed = if nibble >= 8 {
                    i32::from(nibble) - 16
                } else {
                    i32::from(nibble)
                };
                let (c1, c2) = coefs[pred[ch]];
                let sample = (((s1[ch] * c1 + s2[ch] * c2) / 256) + signed * delta[ch])
                    .clamp(i32::from(i16::MIN), i32::from(i16::MAX));
                s2[ch] = s1[ch];
                s1[ch] = sample;
                delta[ch] = ((MS_ADPCM_ADAPTATION[usize::from(nibble)] * delta[ch]) / 256).max(16);
                pcm.extend_from_slice(&(sample as i16).to_le_bytes());
                ch += 1;
                if ch == channels {
                    ch = 0;
                    emitted += 1;
                }
            }
        }
    }
    Ok(wave_pcm(pcm, channels as u16, sample_rate))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn decodes_synthetic_ms_adpcm_stereo_and_mono_wav() {
        let mut fmt = Vec::new();
        fmt.extend_from_slice(&2u16.to_le_bytes()); // MS ADPCM
        fmt.extend_from_slice(&2u16.to_le_bytes()); // stereo
        fmt.extend_from_slice(&44100u32.to_le_bytes());
        fmt.extend_from_slice(&44100u32.to_le_bytes());
        fmt.extend_from_slice(&18u16.to_le_bytes()); // block_align: 14 header + 4 data bytes (8 nibbles = 4 stereo samples)
        fmt.extend_from_slice(&4u16.to_le_bytes()); // 4-bit
        fmt.extend_from_slice(&32u16.to_le_bytes()); // cbSize
        fmt.extend_from_slice(&6u16.to_le_bytes()); // samples_per_block (2 + 4)
        fmt.extend_from_slice(&7u16.to_le_bytes()); // num_coef
        for (c1, c2) in [
            (256i16, 0i16),
            (512, -256),
            (0, 0),
            (192, 64),
            (240, 0),
            (460, -208),
            (392, -232),
        ] {
            fmt.extend_from_slice(&c1.to_le_bytes());
            fmt.extend_from_slice(&c2.to_le_bytes());
        }
        let mut block = Vec::new();
        block.extend_from_slice(&[0u8, 0u8]); // pred L/R
        block.extend_from_slice(&16i16.to_le_bytes());
        block.extend_from_slice(&16i16.to_le_bytes());
        block.extend_from_slice(&100i16.to_le_bytes());
        block.extend_from_slice(&(-100i16).to_le_bytes());
        block.extend_from_slice(&50i16.to_le_bytes());
        block.extend_from_slice(&(-50i16).to_le_bytes());
        block.extend_from_slice(&[0x12, 0x34, 0x89, 0x0F]);
        let mut wav = Vec::new();
        wav.extend_from_slice(b"RIFF");
        let body_len = 4 + 8 + fmt.len() + 8 + block.len();
        wav.extend_from_slice(&(body_len as u32).to_le_bytes());
        wav.extend_from_slice(b"WAVE");
        wav.extend_from_slice(b"fmt ");
        wav.extend_from_slice(&(fmt.len() as u32).to_le_bytes());
        wav.extend_from_slice(&fmt);
        wav.extend_from_slice(b"data");
        wav.extend_from_slice(&(block.len() as u32).to_le_bytes());
        wav.extend_from_slice(&block);

        let decoded = decode_ms_adpcm_wav(&wav).expect("decode synthetic MS ADPCM");
        assert_eq!(&decoded[0..4], b"RIFF");
        assert_eq!(&decoded[8..12], b"WAVE");
        assert_eq!(decoded.len(), 44 + 6 * 2 * 2);
        assert!(Decoder::new(io::Cursor::new(decoded)).is_ok());
    }

    #[test]
    fn decodes_installed_select1_adp_if_present() {
        let path = Path::new(r"C:\Program Files (x86)\Codemasters\Colin McRae Rally 2\Sounds\Music\select1.adp");
        if let Ok(bytes) = std::fs::read(path) {
            let decoded = decode_ms_adpcm_wav(&bytes).expect("decode real select1.adp");
            assert!(decoded.len() > 1_000_000);
            assert!(Decoder::new(io::Cursor::new(decoded)).is_ok());
        }
    }
}

pub fn poll_audio(pending: &mut Option<Receiver<io::Result<Vec<u8>>>>) -> Option<Vec<u8>> {
    let result = pending.as_ref()?.try_recv();
    if matches!(result, Err(TryRecvError::Empty)) {
        return None;
    }
    *pending = None;
    result.ok()?.ok()
}
