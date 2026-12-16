use std::{fmt, io, path::PathBuf};

/// Typed error enum for CMR2 PC binary formats (CMPR, BFL, MS-ADPCM).
#[derive(Debug)]
pub enum FormatError {
    Io(io::Error),
    TruncatedField,
    InvalidCmprEnvelope { path: Option<PathBuf> },
    TruncatedArchive,
    BflDirectoryOutOfBounds,
    InvalidBflEntry,
    InvalidUtf8(std::str::Utf8Error),
    DuplicateBflEntry(String),
    InvalidAdpcm(&'static str),
}

pub type Result<T> = std::result::Result<T, FormatError>;

impl fmt::Display for FormatError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Io(err) => write!(f, "{err}"),
            Self::TruncatedField => f.write_str("Champ binaire tronqué"),
            Self::InvalidCmprEnvelope { path: Some(path) } => {
                write!(f, "Enveloppe CMPR invalide dans {}", path.display())
            }
            Self::InvalidCmprEnvelope { path: None } => f.write_str("Enveloppe CMPR invalide"),
            Self::TruncatedArchive => f.write_str("Archive tronquée"),
            Self::BflDirectoryOutOfBounds => f.write_str("Répertoire BFL hors de l’archive"),
            Self::InvalidBflEntry => f.write_str("Entrée BFL invalide"),
            Self::InvalidUtf8(err) => write!(f, "{err}"),
            Self::DuplicateBflEntry(name) => write!(f, "Entrée BFL en double : {name}"),
            Self::InvalidAdpcm(msg) => f.write_str(msg),
        }
    }
}

impl std::error::Error for FormatError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Io(err) => Some(err),
            Self::InvalidUtf8(err) => Some(err),
            _ => None,
        }
    }
}

impl From<io::Error> for FormatError {
    fn from(err: io::Error) -> Self {
        Self::Io(err)
    }
}

impl From<std::str::Utf8Error> for FormatError {
    fn from(err: std::str::Utf8Error) -> Self {
        Self::InvalidUtf8(err)
    }
}
