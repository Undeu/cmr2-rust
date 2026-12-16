use std::{
    collections::BTreeMap,
    fs,
    io::{self, Read},
    path::Path,
};

use flate2::read::GzDecoder;

use crate::{FormatError, Result};

const MAX_CMPR_BYTES: usize = 64 * 1024 * 1024;

pub fn field<const N: usize>(data: &[u8], offset: usize) -> io::Result<[u8; N]> {
    data.get(offset..offset + N)
        .and_then(|bytes| bytes.try_into().ok())
        .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidData, "Champ binaire tronqué"))
}

pub fn u16_at(data: &[u8], offset: usize) -> io::Result<u16> {
    Ok(u16::from_le_bytes(field(data, offset)?))
}

pub fn u32_at(data: &[u8], offset: usize) -> io::Result<u32> {
    Ok(u32::from_le_bytes(field(data, offset)?))
}

pub fn decode_cmpr_bytes(compressed: &[u8]) -> Result<Vec<u8>> {
    decode_cmpr_reader(compressed, None)
}

pub fn decode_cmpr_file(path: &Path) -> Result<Vec<u8>> {
    let file = fs::File::open(path)?;
    decode_cmpr_reader(file, Some(path))
}

fn decode_cmpr_reader<R: Read>(reader: R, path: Option<&Path>) -> Result<Vec<u8>> {
    let mut data = Vec::new();
    GzDecoder::new(reader)
        .take(MAX_CMPR_BYTES as u64 + 1)
        .read_to_end(&mut data)?;
    if data.len() > MAX_CMPR_BYTES
        || field::<4>(&data, 0)? != *b"CMPR"
        || u32_at(&data, 4)? as usize != data.len() - 8
    {
        return Err(FormatError::InvalidCmprEnvelope {
            path: path.map(Path::to_path_buf),
        });
    }
    Ok(data.split_off(8))
}

pub fn archive(data: &[u8]) -> Result<BTreeMap<&str, &[u8]>> {
    let end = data.len().checked_sub(4).ok_or(FormatError::TruncatedArchive)?;
    let mut offset = u32_at(data, end)? as usize;
    let directory = offset;
    if directory > end {
        return Err(FormatError::BflDirectoryOutOfBounds);
    }
    let mut entries = BTreeMap::new();
    while offset < end {
        let size = u32_at(data, offset)? as usize;
        let start = u32_at(data, offset + 4)? as usize;
        let name_size = u32_at(data, offset + 8)? as usize;
        let name_start = offset + 12;
        offset = name_start + name_size.next_multiple_of(4);
        if name_size == 0 || offset > end || start + size > directory {
            return Err(FormatError::InvalidBflEntry);
        }
        let name = std::str::from_utf8(&data[name_start..name_start + name_size])?;
        if entries.insert(name, &data[start..start + size]).is_some() {
            return Err(FormatError::DuplicateBflEntry(name.to_owned()));
        }
    }
    Ok(entries)
}
