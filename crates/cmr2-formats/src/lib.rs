pub mod adpcm;
pub mod bfl;
pub mod error;

pub use bfl::{archive, decode_cmpr_bytes, decode_cmpr_file, field, u16_at, u32_at};
pub use error::{FormatError, Result};

#[cfg(test)]
mod tests {
    use std::error::Error;
    use std::io::Write;

    use flate2::{Compression, write::GzEncoder};

    use super::*;

    fn build_bfl(entries: &[(&str, &[u8])]) -> Vec<u8> {
        let mut out = Vec::new();
        let mut meta = Vec::new();
        for (name, payload) in entries {
            let offset = out.len() as u32;
            out.extend_from_slice(payload);
            meta.push((*name, offset, payload.len() as u32));
        }
        let dir_offset = out.len() as u32;
        for (name, offset, size) in meta {
            out.extend_from_slice(&size.to_le_bytes());
            out.extend_from_slice(&offset.to_le_bytes());
            out.extend_from_slice(&(name.len() as u32).to_le_bytes());
            out.extend_from_slice(name.as_bytes());
            let pad = (4 - (name.len() % 4)) % 4;
            out.resize(out.len() + pad, 0);
        }
        out.extend_from_slice(&dir_offset.to_le_bytes());
        out
    }

    #[test]
    fn cmpr_roundtrip_and_invalid_envelope() {
        let payload = b"hello cmr2";
        let mut raw = Vec::new();
        raw.extend_from_slice(b"CMPR");
        raw.extend_from_slice(&(payload.len() as u32).to_le_bytes());
        raw.extend_from_slice(payload);
        let mut enc = GzEncoder::new(Vec::new(), Compression::fast());
        enc.write_all(&raw).unwrap();
        let gz = enc.finish().unwrap();
        assert_eq!(decode_cmpr_bytes(&gz).unwrap(), payload);

        let mut bad_enc = GzEncoder::new(Vec::new(), Compression::fast());
        bad_enc.write_all(b"NOPE0000").unwrap();
        let bad_gz = bad_enc.finish().unwrap();
        let err = decode_cmpr_bytes(&bad_gz).unwrap_err();
        assert!(matches!(err, FormatError::InvalidCmprEnvelope { path: None }));
        assert_eq!(err.to_string(), "Enveloppe CMPR invalide");
    }

    #[test]
    fn bfl_archive_valid_truncated_and_duplicate() {
        let bfl = build_bfl(&[("a.txt", b"abc"), ("sub/b.bin", b"12345")]);
        let map = archive(&bfl).unwrap();
        assert_eq!(map.get("a.txt").copied(), Some(b"abc".as_slice()));
        assert_eq!(map.get("sub/b.bin").copied(), Some(b"12345".as_slice()));

        assert!(matches!(archive(b"12"), Err(FormatError::TruncatedArchive)));

        let dup = build_bfl(&[("dup", b"1"), ("dup", b"2")]);
        let err = archive(&dup).unwrap_err();
        assert!(matches!(err, FormatError::DuplicateBflEntry(ref n) if n == "dup"));
        assert_eq!(err.to_string(), "Entrée BFL en double : dup");
    }

    #[test]
    fn adpcm_rejects_invalid_header_and_error_source_chains() {
        let err = adpcm::decode_ms_adpcm_wav(b"NOT_A_WAV").unwrap_err();
        assert!(matches!(err, FormatError::InvalidAdpcm(_)));
        assert_eq!(err.to_string(), "En-tête RIFF/WAVE invalide");
        assert!(err.source().is_none());

        let io_err = FormatError::from(std::io::Error::other("disk"));
        assert!(io_err.source().is_some());
    }
}
