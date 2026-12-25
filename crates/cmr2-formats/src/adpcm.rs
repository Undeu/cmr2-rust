use crate::{FormatError, Result, u32_at};

const MS_ADPCM_ADAPTATION: [i32; 16] = [
    230, 230, 230, 230, 307, 409, 512, 614, 768, 614, 512, 409, 307, 230, 230, 230,
];

/// Wraps raw 16-bit signed little-endian PCM bytes in a RIFF/WAVE header.
pub fn wrap_pcm_wav(pcm: &[u8], channels: u16, sample_rate: u32) -> Vec<u8> {
    let block_align = channels * 2;
    let byte_rate = sample_rate * u32::from(block_align);
    let mut wav = Vec::with_capacity(44 + pcm.len());
    wav.extend_from_slice(b"RIFF");
    wav.extend_from_slice(&(36 + pcm.len() as u32).to_le_bytes());
    wav.extend_from_slice(b"WAVEfmt ");
    wav.extend_from_slice(&16u32.to_le_bytes());
    wav.extend_from_slice(&1u16.to_le_bytes());
    wav.extend_from_slice(&channels.to_le_bytes());
    wav.extend_from_slice(&sample_rate.to_le_bytes());
    wav.extend_from_slice(&byte_rate.to_le_bytes());
    wav.extend_from_slice(&block_align.to_le_bytes());
    wav.extend_from_slice(&16u16.to_le_bytes());
    wav.extend_from_slice(b"data");
    wav.extend_from_slice(&(pcm.len() as u32).to_le_bytes());
    wav.extend_from_slice(pcm);
    wav
}

/// Native Rust decoder for RIFF/WAVE Microsoft ADPCM (`wFormatTag = 0x0002`, 4-bit, mono/stereo),
/// used by CMR2 `.adp` music files without spawning `ffmpeg`.
pub fn decode_ms_adpcm_wav(bytes: &[u8]) -> Result<Vec<u8>> {
    if bytes.len() < 12 || &bytes[0..4] != b"RIFF" || &bytes[8..12] != b"WAVE" {
        return Err(FormatError::InvalidAdpcm("En-tête RIFF/WAVE invalide"));
    }
    let mut pos = 12usize;
    let mut fmt_chunk: Option<&[u8]> = None;
    let mut data_chunk: Option<&[u8]> = None;
    while pos + 8 <= bytes.len() {
        let id = &bytes[pos..pos + 4];
        let size = u32_at(bytes, pos + 4)? as usize;
        let start = pos + 8;
        let end = start.saturating_add(size).min(bytes.len());
        match id {
            b"fmt " => fmt_chunk = Some(&bytes[start..end]),
            b"data" => data_chunk = Some(&bytes[start..end]),
            _ => {}
        }
        pos = start.saturating_add(size + (size & 1));
    }
    let fmt = fmt_chunk.ok_or(FormatError::InvalidAdpcm("Chunk fmt absent"))?;
    let data = data_chunk.ok_or(FormatError::InvalidAdpcm("Chunk data absent"))?;
    if fmt.len() < 16 {
        return Err(FormatError::InvalidAdpcm("Chunk fmt trop court"));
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
        return Err(FormatError::InvalidAdpcm("Format MS ADPCM non supporté"));
    }
    if fmt.len() < 22 {
        return Err(FormatError::InvalidAdpcm("Extension fmt MS ADPCM absente"));
    }
    let samples_per_block = u16::from_le_bytes([fmt[18], fmt[19]]) as usize;
    let num_coef = u16::from_le_bytes([fmt[20], fmt[21]]) as usize;
    if fmt.len() < 22 + num_coef * 4 || num_coef == 0 {
        return Err(FormatError::InvalidAdpcm(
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
    Ok(wrap_pcm_wav(&pcm, channels as u16, sample_rate))
}
