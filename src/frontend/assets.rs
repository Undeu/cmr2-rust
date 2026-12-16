use std::{
    collections::{BTreeMap, HashMap, VecDeque},
    fs, io,
    path::{Path, PathBuf},
};

use crate::gfx::*;

use super::menu::{CARS, COUNTRIES, PARTS, Selection};
use crate::{Result, archive, decode, field, u16_at, u32_at};

pub const LANGUAGES: [&str; 5] = ["english", "french", "spanish", "italian", "german"];
pub const EUROPE: &str = "CountrySpecific/Europe";
pub const MENU: &str = "FrontEnd/res1024.bfl";
pub const COMMON: &str = "FrontEnd/common.bfl";
pub const LEGAL: &str = "CountrySpecific/Europe/FEres1024E.bfl";
pub const HUD: &str = "Game/Bigfiles/com1024.bfl";
pub const SERVICE: &str = "SetupRep/1024/common.bfl";
const GLYPH_PADDING: usize = 1;
const MAX_SERVICE_ARCHIVES: usize = 2;

pub struct Assets {
    game: PathBuf,
    archives: HashMap<String, Vec<u8>>,
    textures: HashMap<(String, String), Texture2D>,
    service_lru: VecDeque<String>,
}

impl Assets {
    pub fn new(game: &Path) -> Self {
        Self {
            game: game.into(),
            archives: HashMap::new(),
            textures: HashMap::new(),
            service_lru: VecDeque::new(),
        }
    }

    fn is_ephemeral_service_pack(pack: &str) -> bool {
        pack.starts_with("SetupRep/") && pack != SERVICE
    }

    fn touch_service_lru(&mut self, pack: &str) {
        if !Self::is_ephemeral_service_pack(pack) {
            return;
        }
        if let Some(pos) = self.service_lru.iter().position(|p| p == pack) {
            self.service_lru.remove(pos);
        }
        self.service_lru.push_back(pack.to_owned());
        while self.service_lru.len() > MAX_SERVICE_ARCHIVES {
            if let Some(evicted) = self.service_lru.pop_front() {
                self.archives.remove(&evicted);
                self.textures.retain(|(p, _), _| p != &evicted);
            }
        }
    }

    pub fn purge_service_archives(&mut self) {
        for evicted in self.service_lru.drain(..) {
            self.archives.remove(&evicted);
            self.textures.retain(|(p, _), _| p != &evicted);
        }
        self.archives
            .retain(|p, _| !Self::is_ephemeral_service_pack(p));
        self.textures
            .retain(|(p, _), _| !Self::is_ephemeral_service_pack(p));
    }

    fn entries(&mut self, pack: &str) -> Result<BTreeMap<&str, &[u8]>> {
        if !self.archives.contains_key(pack) {
            self.archives
                .insert(pack.into(), decode(&self.game.join(pack))?);
        }
        self.touch_service_lru(pack);
        archive(&self.archives[pack])
    }

    pub fn data(&mut self, pack: &str, name: &str) -> Result<&[u8]> {
        self.entries(pack)?
            .get(name)
            .copied()
            .ok_or_else(|| format!("{name} absent de {pack}").into())
    }

    pub fn texture(&mut self, pack: &str, name: &str) -> Result<Texture2D> {
        let key = (pack.to_owned(), name.to_owned());
        if let Some(texture) = self.textures.get(&key) {
            return Ok(texture.clone());
        }
        let bmp = Bitmap::tga(self.data(pack, name)?)?;
        let texture = Texture2D::from_rgba8(bmp.width, bmp.height, &bmp.rgba);
        texture.set_filter(FilterMode::Linear);
        self.textures.insert(key, texture.clone());
        Ok(texture)
    }

    pub fn exit_texture(&self) -> Result<Texture2D> {
        let bmp = Bitmap::tga(&decode(&self.game.join("FrontEnd/exittexture.tga"))?)?;
        Ok(Texture2D::from_rgba8(bmp.width, bmp.height, &bmp.rgba))
    }

    pub fn font(&mut self, pack: &str, name: &str) -> Result<Font> {
        let atlas = Bitmap::tga(self.data(pack, &format!("{name}.tga"))?)?;
        Font::read(self.data(pack, &format!("{name}.pcf"))?, atlas)
    }

    pub fn sound(&mut self, name: &str) -> Result<Vec<u8>> {
        Ok(self.data(COMMON, name)?.to_vec())
    }

    pub fn strings(&mut self, language: usize) -> Result<Strings> {
        let language = LANGUAGES[language];
        let pack = format!("{EUROPE}/{language}text.bfl");
        let files = self.entries(&pack)?;
        let read = |prefix| {
            let name = format!("{prefix}{language}.txt");
            files
                .get(name.as_str())
                .map(|data| {
                    latin1(data)
                        .trim_end_matches('\0')
                        .lines()
                        .map(str::to_owned)
                        .collect()
                })
                .ok_or_else(|| format!("{name} absent de {pack}"))
        };
        Ok(Strings {
            menu: read('f')?,
            race: read('g')?,
            service: read('s')?,
            credits: latin1(&fs::read(
                self.game.join(format!("{EUROPE}/credits_{language}.txt")),
            )?),
        })
    }
}

pub struct Strings {
    pub menu: Vec<String>,
    pub race: Vec<String>,
    pub service: Vec<String>,
    pub credits: String,
}

pub fn latin1(bytes: &[u8]) -> String {
    bytes.iter().copied().map(char::from).collect()
}

struct Bitmap {
    width: u16,
    height: u16,
    rgba: Vec<u8>,
}

struct SyntheticGlyph {
    width: usize,
    height: usize,
    rgba: Vec<u8>,
}

fn dist_to_segment(p: Vec2, a: Vec2, b: Vec2) -> f32 {
    let ab = b - a;
    let denom = ab.length_squared();
    if denom <= 1e-6 {
        return p.distance(a);
    }
    let t = ((p - a).dot(ab) / denom).clamp(0.0, 1.0);
    p.distance(a + ab * t)
}

fn measure_digit_ink(
    atlas: &Bitmap,
    glyphs: &[Glyph],
    chars: &[Option<usize>; 256],
    line: f32,
) -> (usize, f32, f32) {
    let reference = chars[usize::from(b'8')].or(chars[usize::from(b'0')]);
    if let Some(index) = reference {
        let source = glyphs[index].source;
        let gx = (source.x.max(0.0) as usize).min(usize::from(atlas.width));
        let gy = (source.y.max(0.0) as usize).min(usize::from(atlas.height));
        let gw = (source.w.max(0.0) as usize).min(usize::from(atlas.width).saturating_sub(gx));
        let gh = (source.h.max(0.0) as usize).min(usize::from(atlas.height).saturating_sub(gy));
        let glyph_h = gh.max(8);
        let mut min_y = None;
        let mut max_y = None;
        let stride = usize::from(atlas.width) * 4;
        for row in 0..gh {
            let row_offset = (gy + row) * stride + gx * 4;
            for col in 0..gw {
                if atlas.rgba[row_offset + col * 4 + 3] >= 128 {
                    min_y = Some(min_y.map_or(row, |m: usize| m.min(row)));
                    max_y = Some(max_y.map_or(row, |m: usize| m.max(row)));
                }
            }
        }
        if let (Some(top), Some(bottom)) = (min_y, max_y) {
            return (glyph_h, top as f32, (bottom + 1) as f32);
        }
        return (glyph_h, glyph_h as f32 * 0.15, glyph_h as f32 * 0.85);
    }
    let glyph_h = (line.round() as usize).max(12);
    (glyph_h, glyph_h as f32 * 0.15, glyph_h as f32 * 0.85)
}

fn rasterize_multiply_glyph(glyph_h: usize, ink_top: f32, ink_bottom: f32) -> SyntheticGlyph {
    let ink_h = (ink_bottom - ink_top).max(6.0);
    let cy = 0.5 * (ink_top + ink_bottom);
    let stroke = (ink_h * 0.145).clamp(1.6, 4.5);
    let width = (ink_h * 0.62).round().max(6.0) as usize;
    let cx = width as f32 * 0.5;
    let arm = ink_h * 0.23;
    let radius = stroke * 0.52;
    let seg1 = (vec2(cx - arm, cy - arm), vec2(cx + arm, cy + arm));
    let seg2 = (vec2(cx - arm, cy + arm), vec2(cx + arm, cy - arm));
    let mut rgba = vec![0u8; width * glyph_h * 4];
    for y in 0..glyph_h {
        for x in 0..width {
            let mut hits = 0u32;
            for sy in 0..4 {
                for sx in 0..4 {
                    let p = vec2(
                        x as f32 + (sx as f32 + 0.5) * 0.25,
                        y as f32 + (sy as f32 + 0.5) * 0.25,
                    );
                    let d = dist_to_segment(p, seg1.0, seg1.1)
                        .min(dist_to_segment(p, seg2.0, seg2.1));
                    if d <= radius {
                        hits += 1;
                    }
                }
            }
            let offset = (y * width + x) * 4;
            rgba[offset..offset + 4].copy_from_slice(&[255, 255, 255, (hits * 255 / 16) as u8]);
        }
    }
    SyntheticGlyph {
        width,
        height: glyph_h,
        rgba,
    }
}

fn rasterize_infinity_glyph(glyph_h: usize, ink_top: f32, ink_bottom: f32) -> SyntheticGlyph {
    let ink_h = (ink_bottom - ink_top).max(6.0);
    let cy = 0.5 * (ink_top + ink_bottom);
    let stroke = (ink_h * 0.145).clamp(1.6, 4.5);
    let width = (ink_h * 1.38).round().max(12.0) as usize;
    let cx = width as f32 * 0.5;
    let half_h = (ink_h * 0.36).max(2.5);
    let half_w = (width as f32 * 0.5 - stroke * 0.65 - 0.5).max(3.0);
    let radius = stroke * 0.55;
    const SAMPLES: usize = 128;
    let mut points = [Vec2::ZERO; SAMPLES];
    for (i, point) in points.iter_mut().enumerate() {
        let angle = i as f32 * std::f32::consts::TAU / SAMPLES as f32;
        let s = angle.sin();
        let c = angle.cos();
        let denom = 1.0 + s * s;
        *point = vec2(
            cx + half_w * c / denom,
            cy + (half_h / 0.353_553) * s * c / denom,
        );
    }
    let mut rgba = vec![0u8; width * glyph_h * 4];
    for y in 0..glyph_h {
        for x in 0..width {
            let mut hits = 0u32;
            for sy in 0..4 {
                for sx in 0..4 {
                    let p = vec2(
                        x as f32 + (sx as f32 + 0.5) * 0.25,
                        y as f32 + (sy as f32 + 0.5) * 0.25,
                    );
                    let mut min_d = f32::INFINITY;
                    for i in 0..SAMPLES {
                        let a = points[i];
                        let b = points[(i + 1) % SAMPLES];
                        min_d = min_d.min(dist_to_segment(p, a, b));
                    }
                    if min_d <= radius {
                        hits += 1;
                    }
                }
            }
            let offset = (y * width + x) * 4;
            rgba[offset..offset + 4].copy_from_slice(&[255, 255, 255, (hits * 255 / 16) as u8]);
        }
    }
    SyntheticGlyph {
        width,
        height: glyph_h,
        rgba,
    }
}

impl Bitmap {
    fn tga(data: &[u8]) -> Result<Self> {
        let header = field::<18>(data, 0)?;
        let width = u16_at(data, 12)?;
        let height = u16_at(data, 14)?;
        let stride = usize::from(header[16] / 8);
        if header[1] != 0
            || header[2] != 2
            || !matches!(header[16], 24 | 32)
            || width == 0
            || height == 0
        {
            return Err("Format TGA d’interface non reconnu".into());
        }
        let start = 18 + usize::from(header[0]);
        let count = usize::from(width) * usize::from(height);
        let pixels = data
            .get(start..start + count * stride)
            .ok_or("Pixels TGA tronqués")?;
        let mut rgba = Vec::with_capacity(count * 4);
        let row_size = usize::from(width) * stride;
        let top_down = header[17] & 0x20 != 0;
        let opaque = stride == 3 || header[17] & 0xf == 0;
        for row in 0..usize::from(height) {
            let y = if top_down {
                row
            } else {
                usize::from(height) - 1 - row
            };
            let row = &pixels[y * row_size..(y + 1) * row_size];
            for column in 0..usize::from(width) {
                let i = if header[17] & 0x10 == 0 {
                    column
                } else {
                    usize::from(width) - 1 - column
                };
                let pixel = &row[i * stride..(i + 1) * stride];
                rgba.extend_from_slice(&[
                    pixel[2],
                    pixel[1],
                    pixel[0],
                    if opaque { 255 } else { pixel[3] },
                ]);
            }
        }
        Ok(Self {
            width,
            height,
            rgba,
        })
    }

    #[cfg(test)]
    fn pad_glyphs(self, glyphs: &mut [Glyph]) -> Result<Self> {
        let mut owned = glyphs.to_vec();
        let padded = self.pad_glyphs_with_extras(&mut owned, &[])?;
        glyphs.clone_from_slice(&owned);
        Ok(padded)
    }

    fn pad_glyphs_with_extras(
        self,
        glyphs: &mut Vec<Glyph>,
        extras: &[SyntheticGlyph],
    ) -> Result<Self> {
        let total = glyphs.len() + extras.len();
        if total == 0 {
            return Ok(self);
        }

        let source_width = usize::from(self.width);
        let source_height = usize::from(self.height);
        let (mut max_width, mut max_height) =
            glyphs.iter().fold((0, 0), |(width, height), glyph| {
                (
                    width.max(glyph.source.w as usize),
                    height.max(glyph.source.h as usize),
                )
            });
        for extra in extras {
            max_width = max_width.max(extra.width);
            max_height = max_height.max(extra.height);
        }
        let cell_width = max_width + 2 * GLYPH_PADDING;
        let cell_height = max_height + 2 * GLYPH_PADDING;
        let columns = (source_width / cell_width).clamp(1, total);
        let width = u16::try_from(columns * cell_width)?;
        let height = u16::try_from(total.div_ceil(columns) * cell_height)?;
        let stride = usize::from(width) * 4;
        // White RGB keeps the antialiased edges from darkening as alpha fades to zero.
        let mut rgba = [255, 255, 255, 0].repeat(usize::from(width) * usize::from(height));

        for (index, glyph) in glyphs.iter_mut().enumerate() {
            let source = &mut glyph.source;
            let (x, y) = (source.x as usize, source.y as usize);
            let (w, h) = (source.w as usize, source.h as usize);
            if x + w > source_width || y + h > source_height {
                return Err("Glyphe PCF hors de sa texture".into());
            }
            let left = (index % columns) * cell_width + GLYPH_PADDING;
            let top = (index / columns) * cell_height + GLYPH_PADDING;
            for row in 0..h {
                let from = ((y + row) * source_width + x) * 4;
                let to = (top + row) * stride + left * 4;
                rgba[to..to + w * 4].copy_from_slice(&self.rgba[from..from + w * 4]);
            }
            source.x = left as f32;
            source.y = top as f32;
        }

        let base = glyphs.len();
        for (offset, extra) in extras.iter().enumerate() {
            let index = base + offset;
            let left = (index % columns) * cell_width + GLYPH_PADDING;
            let top = (index / columns) * cell_height + GLYPH_PADDING;
            for row in 0..extra.height {
                let from = row * extra.width * 4;
                let to = (top + row) * stride + left * 4;
                rgba[to..to + extra.width * 4]
                    .copy_from_slice(&extra.rgba[from..from + extra.width * 4]);
            }
            glyphs.push(Glyph {
                source: Rect::new(
                    left as f32,
                    top as f32,
                    extra.width as f32,
                    extra.height as f32,
                ),
                kerning: Vec::new(),
            });
        }

        Ok(Self {
            width,
            height,
            rgba,
        })
    }
}

#[derive(Clone)]
pub struct Font {
    atlas: Texture2D,
    chars: [Option<usize>; 256],
    glyphs: Vec<Glyph>,
    multiply_glyph: Option<usize>,
    infinity_glyph: Option<usize>,
    pub line: f32,
    space: f32,
    spacing: f32,
}

#[derive(Clone)]
struct Glyph {
    source: Rect,
    kerning: Vec<(u8, f32)>,
}

impl Font {
    fn read(data: &[u8], atlas: Bitmap) -> Result<Self> {
        if u32_at(data, 0)? != 3 {
            return Err("Version PCF inconnue".into());
        }
        let count = u32_at(data, 4)? as usize;
        let glyph_start = 24 + 512;
        if count > data.len().saturating_sub(glyph_start) / 16 {
            return Err("Table PCF tronquée".into());
        }
        let mut glyphs = Vec::with_capacity(count);
        for index in 0..count {
            let offset = glyph_start + index * 16;
            let start = u32_at(data, offset + 12)? as usize;
            let kern_count = usize::from(data[offset + 9]);
            let mut kerning = Vec::with_capacity(kern_count);
            for i in 0..kern_count {
                let k = start + 4 * i;
                kerning.push((
                    field::<1>(data, k)?[0],
                    f32::from(i16::from_le_bytes(field(data, k + 2)?)),
                ));
            }
            glyphs.push(Glyph {
                source: Rect::new(
                    f32::from(u16_at(data, offset)?),
                    f32::from(u16_at(data, offset + 2)?),
                    f32::from(u16_at(data, offset + 4)?),
                    f32::from(u16_at(data, offset + 6)?),
                ),
                kerning,
            });
        }
        let mut chars = [None; 256];
        for (index, slot) in chars.iter_mut().enumerate() {
            let mapped = u16_at(data, 24 + 2 * index)? as usize;
            *slot = (mapped < count).then_some(mapped);
        }
        let line = u32_at(data, 8)? as f32;
        let (glyph_h, ink_top, ink_bottom) = measure_digit_ink(&atlas, &glyphs, &chars, line);
        let extras = [
            rasterize_multiply_glyph(glyph_h, ink_top, ink_bottom),
            rasterize_infinity_glyph(glyph_h, ink_top, ink_bottom),
        ];
        let base = glyphs.len();
        let bitmap = atlas.pad_glyphs_with_extras(&mut glyphs, &extras)?;
        let atlas = Texture2D::from_rgba8(bitmap.width, bitmap.height, &bitmap.rgba);
        atlas.set_filter(FilterMode::Linear);
        Ok(Self {
            atlas,
            chars,
            glyphs,
            multiply_glyph: Some(base),
            infinity_glyph: Some(base + 1),
            line,
            space: u32_at(data, 12)? as f32,
            spacing: u32_at(data, 16)? as i32 as f32,
        })
    }

    fn code(&self, c: char) -> u8 {
        if c == '×' {
            return b'x';
        }
        let byte = u8::try_from(u32::from(c)).unwrap_or(match c {
            '\u{2019}' => b'\'',
            '\u{2013}' | '\u{2014}' => b'-',
            '\u{2026}' => b'.',
            _ => b'?',
        });
        if byte == b' ' || self.chars[usize::from(byte)].is_some() {
            return byte;
        }
        match c {
            'à' | 'â' | 'ä' => b'a',
            'À' | 'Â' | 'Ä' => b'A',
            'é' | 'è' | 'ê' | 'ë' => b'e',
            'É' | 'È' | 'Ê' | 'Ë' => b'E',
            'î' | 'ï' => b'i',
            'Î' | 'Ï' => b'I',
            'ô' | 'ö' => b'o',
            'Ô' | 'Ö' => b'O',
            'ù' | 'û' | 'ü' => b'u',
            'Ù' | 'Û' | 'Ü' => b'U',
            'ç' => b'c',
            'Ç' => b'C',
            'ñ' => b'n',
            'Ñ' => b'N',
            _ => byte,
        }
    }

    fn layout(&self, text: &str, mut draw: impl FnMut(Rect, f32)) -> f32 {
        let mut x = 0.0;
        let mut chars = text.chars().peekable();
        while let Some(c) = chars.next() {
            if c == ' ' {
                x += self.space;
                continue;
            }
            let (index, regular_code) = match c {
                '×' => (
                    self.multiply_glyph.or(self.chars[usize::from(b'x')]),
                    None,
                ),
                '∞' => (
                    self.infinity_glyph.or(self.chars[usize::from(b'?')]),
                    None,
                ),
                _ => {
                    let code = self.code(c);
                    if code == b' ' {
                        x += self.space;
                        continue;
                    }
                    (self.chars[usize::from(code)], Some(code))
                }
            };
            if let Some(index) = index {
                let glyph = &self.glyphs[index];
                draw(glyph.source, x);
                let next_code = chars
                    .peek()
                    .copied()
                    .filter(|&next| !matches!(next, ' ' | '×' | '∞'))
                    .map(|next| self.code(next));
                let kern = regular_code.and_then(|_| {
                    glyph
                        .kerning
                        .iter()
                        .find(|(next, _)| Some(*next) == next_code)
                });
                x += glyph.source.w + self.spacing + kern.map_or(0.0, |entry| entry.1);
            }
        }
        x
    }

    pub fn width(&self, text: &str) -> f32 {
        self.layout(text, |_, _| {})
    }

    pub fn height(&self, text: &str) -> f32 {
        let mut height = 0.0_f32;
        self.layout(text, |source, _| height = height.max(source.h));
        height
    }

    pub fn draw_scaled(&self, text: &str, x: f32, y: f32, scale: Vec2, color: Color) {
        self.layout(text, |source, offset| {
            if source.w > 0.0 && source.h > 0.0 {
                let pad = GLYPH_PADDING as f32;
                let source = Rect::new(
                    source.x - pad,
                    source.y - pad,
                    source.w + 2.0 * pad,
                    source.h + 2.0 * pad,
                );
                draw_texture_ex(
                    &self.atlas,
                    x + (offset - pad) * scale.x,
                    y - pad * scale.y,
                    color,
                    DrawTextureParams {
                        dest_size: Some(vec2(source.w, source.h) * scale),
                        source: Some(source),
                        ..Default::default()
                    },
                );
            }
        });
    }
}

pub fn draw_sprite(texture: &Texture2D, rect: Rect, tint: Color) {
    draw_texture_ex(
        texture,
        rect.x,
        rect.y,
        tint,
        DrawTextureParams {
            dest_size: Some(rect.size()),
            ..Default::default()
        },
    );
}

pub fn export(game: &Path, output: &Path) -> Result<()> {
    if output.starts_with(game) {
        return Err("Choisir un dossier d’export hors de l’installation".into());
    }
    if let Some(parent) = output.parent() {
        fs::create_dir_all(parent)?;
    }
    // create_dir rejects a pre-existing root, including junctions and symlinks.
    fs::create_dir(output)?;
    let mut count = 0;
    for folder in [
        "FrontEnd",
        EUROPE,
        "SetupRep/640",
        "SetupRep/1024",
        "Game/Bigfiles",
        "Game/Info",
        "Sounds/Music",
    ] {
        for source in fs::read_dir(game.join(folder))? {
            let source = source?;
            if source.file_type()?.is_dir() {
                continue;
            }
            let name = source.file_name();
            let lower = name.to_string_lossy().to_ascii_lowercase();
            if (folder == "Game/Bigfiles" && !lower.starts_with("com"))
                || (folder == "Sounds/Music" && !lower.starts_with("select"))
            {
                continue;
            }
            let dest = output.join(folder);
            if lower.ends_with(".bfl") {
                let dir = dest.join(&name);
                fs::create_dir_all(&dir)?;
                for (entry, data) in archive(&decode(&source.path())?)? {
                    if entry.contains(['/', '\\', ':']) || matches!(entry, "." | "..") {
                        return Err(format!("Nom d’entrée BFL invalide : {entry}").into());
                    }
                    fs::write(dir.join(entry), data)?;
                    count += 1;
                }
            } else {
                fs::create_dir_all(&dest)?;
                if lower == "exittexture.tga" {
                    fs::write(dest.join(name), decode(&source.path())?)?;
                } else {
                    fs::copy(source.path(), dest.join(name))?;
                }
                count += 1;
            }
        }
    }
    let dir = output.join("FrontEnd/Videos");
    fs::create_dir_all(&dir)?;
    for name in ["cm.bik", "intro.bik"] {
        fs::copy(game.join("FrontEnd/Videos").join(name), dir.join(name))?;
        count += 1;
    }
    println!(
        "{count} ressources d’interface extraites dans {}",
        output.display()
    );
    Ok(())
}

pub fn validate(game: &Path) -> Result<()> {
    let mut assets = Assets::new(game);
    let mut pictures = 0;
    for pack in [MENU, HUD, LEGAL, SERVICE] {
        for (name, bytes) in assets.entries(pack)? {
            if name.ends_with(".tga") {
                Bitmap::tga(bytes)
                    .map_err(|error| io::Error::other(format!("{pack}/{name}: {error}")))?;
                pictures += 1;
            }
        }
    }
    for (prefix, variant, _) in CARS {
        for view in ['f', 'b'] {
            assets.data(MENU, &format!("{prefix}{view}{variant}.tga"))?;
        }
    }
    for part in PARTS {
        assets.data(SERVICE, &format!("{part}.tga"))?;
    }
    for (country, (prefix, count)) in COUNTRIES.into_iter().enumerate() {
        assets.data(MENU, &format!("b{prefix}.tga"))?;
        let mut select = Selection {
            country,
            ..Selection::default()
        };
        for stage in 0..count {
            select.stage = stage;
            let map = select.stage_name(stage);
            assets.data(COMMON, &format!("{map}.dmd"))?;
            let pack = select.service_pack();
            Bitmap::tga(assets.data(&pack, &format!("{map}.tga"))?)?;
            pictures += 1;
        }
    }
    for language in 0..LANGUAGES.len() {
        let text = assets.strings(language)?;
        if text.menu.len() < 533 || text.race.len() < 261 || text.service.len() < 326 {
            return Err("Table localisée incomplète".into());
        }
    }
    let entries = assets.entries(COMMON)?;
    let maps = entries
        .iter()
        .filter(|(name, _)| name.ends_with(".dmd"))
        .count();
    if entries
        .iter()
        .any(|(name, map)| name.ends_with(".dmd") && map.len() < 324)
    {
        return Err("Carte DMD tronquée".into());
    }
    println!(
        "{pictures} textures TGA, {maps} cartes DMD et {} langues validées",
        LANGUAGES.len()
    );
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn separates_adjacent_glyphs_for_linear_filtering() {
        let pixels = [[255, 255, 255, 255], [255, 255, 255, 128]];
        let atlas = Bitmap {
            width: 2,
            height: 1,
            rgba: pixels.concat(),
        };
        let mut glyphs = [0.0, 1.0].map(|x| Glyph {
            source: Rect::new(x, 0.0, 1.0, 1.0),
            kerning: Vec::new(),
        });
        let padded = atlas.pad_glyphs(&mut glyphs).unwrap();
        let stride = usize::from(padded.width) * 4;

        for (glyph, pixel) in glyphs.iter().zip(pixels) {
            let source = glyph.source;
            assert_eq!(source.size(), Vec2::ONE);
            let left = source.x as usize - 1;
            let top = source.y as usize - 1;
            for row in 0..3 {
                for col in 0..3 {
                    let offset = (top + row) * stride + (left + col) * 4;
                    let expected = if row == 1 && col == 1 {
                        pixel
                    } else {
                        [255, 255, 255, 0]
                    };
                    assert_eq!(padded.rgba[offset..offset + 4], expected);
                }
            }
        }
    }

    #[test]
    fn synthesizes_padded_multiply_and_infinity_glyphs() {
        let atlas = Bitmap {
            width: 32,
            height: 32,
            rgba: [255, 255, 255, 255].repeat(32 * 32),
        };
        let mut glyphs = vec![Glyph {
            source: Rect::new(0.0, 0.0, 12.0, 24.0),
            kerning: Vec::new(),
        }];
        let extras = [
            rasterize_multiply_glyph(24, 3.0, 21.0),
            rasterize_infinity_glyph(24, 3.0, 21.0),
        ];
        for extra in &extras {
            assert!(extra.width >= 6 && extra.height == 24);
            assert!(extra.rgba.chunks_exact(4).any(|px| px[3] > 200));
            assert!(extra.rgba.chunks_exact(4).any(|px| px[3] == 0));
        }
        assert!(extras[1].width > extras[0].width);
        let padded = atlas.pad_glyphs_with_extras(&mut glyphs, &extras).unwrap();
        assert_eq!(glyphs.len(), 3);
        let stride = usize::from(padded.width) * 4;
        for glyph in &glyphs[1..] {
            let left = glyph.source.x as usize;
            let top = glyph.source.y as usize;
            let w = glyph.source.w as usize;
            let h = glyph.source.h as usize;
            for col in (left - 1)..=(left + w) {
                assert_eq!(padded.rgba[(top - 1) * stride + col * 4 + 3], 0);
                assert_eq!(padded.rgba[(top + h) * stride + col * 4 + 3], 0);
            }
        }
    }

    #[test]
    fn service_archive_lru_evicts_oldest_and_purge_preserves_resident_packs() {
        let mut assets = Assets::new(Path::new("."));
        assets.archives.insert(MENU.to_owned(), vec![1, 2, 3]);
        assets.archives.insert(SERVICE.to_owned(), vec![4, 5, 6]);
        for pack in [
            "SetupRep/1024/finDay1.bfl",
            "SetupRep/1024/greDay1.bfl",
            "SetupRep/1024/sweDay1.bfl",
        ] {
            assets.archives.insert(pack.to_owned(), vec![9]);
            assets.touch_service_lru(pack);
        }
        assert!(!assets.archives.contains_key("SetupRep/1024/finDay1.bfl"));
        assert!(assets.archives.contains_key("SetupRep/1024/greDay1.bfl"));
        assert!(assets.archives.contains_key("SetupRep/1024/sweDay1.bfl"));
        assert!(assets.archives.contains_key(MENU));
        assert!(assets.archives.contains_key(SERVICE));

        assets.purge_service_archives();
        assert!(!assets.archives.contains_key("SetupRep/1024/greDay1.bfl"));
        assert!(!assets.archives.contains_key("SetupRep/1024/sweDay1.bfl"));
        assert!(assets.archives.contains_key(MENU));
        assert!(assets.archives.contains_key(SERVICE));
    }
}
