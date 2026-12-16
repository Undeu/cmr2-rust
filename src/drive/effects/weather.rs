#[allow(unused_imports)]
use super::*;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(in crate::drive) enum Weather {
    #[default]
    Clear,
    Cloudy,
    Mist,
    Rain(f32),
    Snow(f32),
}

impl Weather {
    pub fn from_menu(choice: usize, snowy: bool) -> Self {
        match choice {
            0 if snowy => [Self::Clear, Self::Snow(0.45), Self::Snow(0.72)][rand::gen_range(0, 3)],
            0 => [Self::Clear, Self::Clear, Self::Cloudy, Self::Rain(0.32)][rand::gen_range(0, 4)],
            2 => Self::Cloudy,
            3 => Self::Mist,
            4 => Self::Rain(0.32),
            5 => Self::Rain(0.64),
            6 => Self::Rain(1.0),
            7 => Self::Snow(0.45),
            8 => Self::Snow(0.72),
            9 => Self::Snow(1.0),
            _ => Self::Clear,
        }
    }

    #[cfg(not(feature = "demo"))]
    pub fn from_env() -> Option<Self> {
        let raw = std::env::var("CMR2_WEATHER").ok()?;
        match raw.trim().to_ascii_lowercase().as_str() {
            "clear" => Some(Self::Clear),
            "cloudy" | "overcast" => Some(Self::Cloudy),
            "mist" | "fog" => Some(Self::Mist),
            "rain" => Some(Self::Rain(0.64)),
            "storm" => Some(Self::Rain(1.0)),
            "snow" => Some(Self::Snow(0.60)),
            "blizzard" => Some(Self::Snow(1.0)),
            _ => None,
        }
    }

    pub(super) fn wetness(self) -> f32 {
        match self {
            Self::Rain(intensity) => intensity,
            Self::Mist => 0.12,
            _ => 0.0,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum Surface {
    Hard,
    Gravel,
    Soil,
    Grass,
    Snow,
    Mud,
    Water(f32),
}

pub(super) fn surface(id: u16) -> Surface {
    use crate::drive::terrain::SurfaceKind;
    match SurfaceKind::from_id(id) {
        SurfaceKind::ShallowWater => Surface::Water(0.06),
        SurfaceKind::DeepWater => Surface::Water(0.22),
        SurfaceKind::Mud => Surface::Mud,
        SurfaceKind::PackedSnow
        | SurfaceKind::GrainySnow
        | SurfaceKind::SnowBank
        | SurfaceKind::SnowField
        | SurfaceKind::SnowScrub => Surface::Snow,
        SurfaceKind::Gravel => Surface::Gravel,
        SurfaceKind::Grass | SurfaceKind::SoilGrassEdge => Surface::Grass,
        SurfaceKind::Soil => Surface::Soil,
        _ => Surface::Hard,
    }
}


#[derive(Clone, Copy, Debug, PartialEq)]
pub(in crate::drive) enum Preview {
    Water,
    Mud,
    Rain,
    Snow,
    Damage,
    Fireworks,
    Terrain,
}

impl Preview {
    pub fn from_env() -> Option<Self> {
        if cfg!(feature = "demo") {
            return None;
        }
        match std::env::var("CMR2_EFFECTS_PREVIEW").ok()?.as_str() {
            "water" => Some(Self::Water),
            "mud" => Some(Self::Mud),
            "rain" => Some(Self::Rain),
            "snow" => Some(Self::Snow),
            "damage" => Some(Self::Damage),
            "fireworks" => Some(Self::Fireworks),
            "terrain" => Some(Self::Terrain),
            _ => None,
        }
    }
}
