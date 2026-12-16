use super::types::{Color, Vec3, vec3};

pub fn srgb_to_linear_f32(c: f32) -> f32 {
    let x = c.clamp(0.0, 1.0);
    if x <= 0.04045 {
        x / 12.92
    } else {
        ((x + 0.055) / 1.055).powf(2.4)
    }
}

pub fn srgb_u8_to_linear_f32(v: u8) -> f32 {
    srgb_to_linear_f32(f32::from(v) / 255.0)
}

pub fn srgb_u8_to_linear(rgb: [u8; 3]) -> Vec3 {
    vec3(
        srgb_u8_to_linear_f32(rgb[0]),
        srgb_u8_to_linear_f32(rgb[1]),
        srgb_u8_to_linear_f32(rgb[2]),
    )
}

pub fn linear_to_srgb_f32(c: f32) -> f32 {
    let x = c.clamp(0.0, 1.0);
    if x <= 0.003_130_8 {
        x * 12.92
    } else {
        1.055 * x.powf(1.0 / 2.4) - 0.055
    }
}

pub fn linear_to_srgb_u8(x: f32) -> u8 {
    (linear_to_srgb_f32(x) * 255.0).round().clamp(0.0, 255.0) as u8
}

pub fn linear_to_srgb_rgb_u8(c: Vec3) -> [u8; 3] {
    [
        linear_to_srgb_u8(c.x),
        linear_to_srgb_u8(c.y),
        linear_to_srgb_u8(c.z),
    ]
}

pub fn linear_to_srgb_color(c: Vec3) -> Color {
    Color::new(
        linear_to_srgb_f32(c.x),
        linear_to_srgb_f32(c.y),
        linear_to_srgb_f32(c.z),
        1.0,
    )
}
