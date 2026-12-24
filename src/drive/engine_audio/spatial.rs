// Speaker bits in WAVEFORMATEXTENSIBLE order. The rear buses can use the
// side pair on a 5.1 layout, which has only one surround pair.
pub(super) const FRONT_LEFT: u32 = 0x01;
pub(super) const FRONT_RIGHT: u32 = 0x02;
pub(super) const CENTER: u32 = 0x04;

#[derive(Clone, Copy, Default)]
pub(super) struct CarSound {
    pub engine: f32,
    pub exhaust: f32,
    pub tires: [f32; 4],
}

pub(super) fn speaker_order(channels: usize, mask: u32) -> Vec<u32> {
    if channels <= 1 {
        return vec![CENTER; channels];
    }
    if mask.count_ones() as usize == channels && mask & (FRONT_LEFT | FRONT_RIGHT | CENTER) != 0 {
        return (0..32)
            .map(|bit| 1 << bit)
            .filter(|bit| mask & bit != 0)
            .collect();
    }
    let mut speakers = vec![0; channels];
    speakers[..2].copy_from_slice(&[FRONT_LEFT, FRONT_RIGHT]);
    speakers
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn resolves_speaker_order_from_channel_mask_or_falls_back_to_stereo_pair() {
        assert_eq!(speaker_order(2, 0), [FRONT_LEFT, FRONT_RIGHT]);
        assert_eq!(speaker_order(6, 0), [FRONT_LEFT, FRONT_RIGHT, 0, 0, 0, 0]);
        assert_eq!(speaker_order(1, 0), [CENTER]);
        assert_eq!(
            speaker_order(6, 0x3f),
            [FRONT_LEFT, FRONT_RIGHT, CENTER, 0x08, 0x10, 0x20]
        );
    }
}
