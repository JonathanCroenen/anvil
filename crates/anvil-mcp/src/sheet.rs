//! Draws on rendered images and combines them into one labeled grid.

use anyhow::{Context, Result, ensure};
use glam::{Mat4, Vec2, Vec3, Vec4};

const SEPARATOR_PX: u32 = 2;
const SEPARATOR_COLOR: [u8; 3] = [148, 158, 172];
const EMPTY_CELL_COLOR: [u8; 3] = [230, 234, 240];
const LABEL_BACKGROUND: [u8; 3] = [30, 41, 59];
const LABEL_COLOR: [u8; 3] = [248, 250, 252];

pub const STRESS_LEGEND_HEIGHT: u32 = 28;
const STRESS_LEGEND_STOPS: [[u8; 3]; 5] = [
    [46, 82, 158],
    [31, 173, 199],
    [166, 217, 56],
    [245, 133, 26],
    [235, 31, 31],
];

const GLYPH_WIDTH: u32 = 5;
const GLYPH_HEIGHT: u32 = 7;

/// Rows of a 5 x 7 glyph, with the leftmost pixel in bit 4.
fn glyph(c: char) -> [u8; GLYPH_HEIGHT as usize] {
    match c {
        '0' => [0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E],
        '1' => [0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E],
        '2' => [0x0E, 0x11, 0x01, 0x02, 0x04, 0x08, 0x1F],
        '3' => [0x1F, 0x02, 0x04, 0x02, 0x01, 0x11, 0x0E],
        '4' => [0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02],
        '5' => [0x1F, 0x10, 0x1E, 0x01, 0x01, 0x11, 0x0E],
        '6' => [0x06, 0x08, 0x10, 0x1E, 0x11, 0x11, 0x0E],
        '7' => [0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08],
        '8' => [0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E],
        '9' => [0x0E, 0x11, 0x11, 0x0F, 0x01, 0x02, 0x0C],
        '.' => [0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x0C],
        '=' => [0x00, 0x00, 0x1F, 0x00, 0x1F, 0x00, 0x00],
        '-' => [0x00, 0x00, 0x00, 0x1F, 0x00, 0x00, 0x00],
        ':' => [0x00, 0x0C, 0x0C, 0x00, 0x0C, 0x0C, 0x00],
        '/' => [0x01, 0x02, 0x02, 0x04, 0x08, 0x08, 0x10],
        '%' => [0x19, 0x1A, 0x02, 0x04, 0x08, 0x0B, 0x13],
        't' => [0x08, 0x08, 0x1C, 0x08, 0x08, 0x09, 0x06],
        's' => [0x00, 0x00, 0x0E, 0x10, 0x0E, 0x01, 0x1E],
        'A' => [0x0E, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11],
        'B' => [0x1E, 0x11, 0x11, 0x1E, 0x11, 0x11, 0x1E],
        'C' => [0x0E, 0x11, 0x10, 0x10, 0x10, 0x11, 0x0E],
        'D' => [0x1C, 0x12, 0x11, 0x11, 0x11, 0x12, 0x1C],
        'E' => [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x1F],
        'F' => [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x10],
        'G' => [0x0E, 0x11, 0x10, 0x17, 0x11, 0x11, 0x0F],
        'H' => [0x11, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11],
        'I' => [0x0E, 0x04, 0x04, 0x04, 0x04, 0x04, 0x0E],
        'J' => [0x07, 0x02, 0x02, 0x02, 0x02, 0x12, 0x0C],
        'K' => [0x11, 0x12, 0x14, 0x18, 0x14, 0x12, 0x11],
        'L' => [0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1F],
        'M' => [0x11, 0x1B, 0x15, 0x15, 0x11, 0x11, 0x11],
        'N' => [0x11, 0x19, 0x15, 0x13, 0x11, 0x11, 0x11],
        'O' => [0x0E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E],
        'P' => [0x1E, 0x11, 0x11, 0x1E, 0x10, 0x10, 0x10],
        'Q' => [0x0E, 0x11, 0x11, 0x11, 0x15, 0x12, 0x0D],
        'R' => [0x1E, 0x11, 0x11, 0x1E, 0x14, 0x12, 0x11],
        'S' => [0x0F, 0x10, 0x10, 0x0E, 0x01, 0x01, 0x1E],
        'T' => [0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04],
        'U' => [0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E],
        'V' => [0x11, 0x11, 0x11, 0x11, 0x11, 0x0A, 0x04],
        'W' => [0x11, 0x11, 0x11, 0x15, 0x15, 0x1B, 0x11],
        'X' => [0x11, 0x11, 0x0A, 0x04, 0x0A, 0x11, 0x11],
        'Y' => [0x11, 0x11, 0x0A, 0x04, 0x04, 0x04, 0x04],
        'Z' => [0x1F, 0x01, 0x02, 0x04, 0x08, 0x10, 0x1F],
        _ => [0; GLYPH_HEIGHT as usize],
    }
}

/// Grid of `count` equally sized cells: as many columns as rows, or one more.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Grid {
    pub columns: u32,
    pub rows: u32,
}

impl Grid {
    pub fn for_count(count: usize) -> Self {
        let count = count.max(1) as u32;
        let columns = f64::from(count).sqrt().ceil() as u32;
        Self {
            columns,
            rows: count.div_ceil(columns),
        }
    }

    /// Height that gives cells an aspect ratio of 4:3 in a sheet `width` pixels wide.
    pub fn default_height(&self, width: u32) -> u32 {
        (width * 3 * self.rows).div_ceil(4 * self.columns)
    }

    /// Size of one cell when the sheet is about `size` pixels, separators included.
    pub fn cell_size(&self, [width, height]: [u32; 2]) -> [u32; 2] {
        let cell = |total: u32, count: u32| {
            let count = count.max(1);
            (total.saturating_sub((count - 1) * SEPARATOR_PX) / count).max(1)
        };
        [cell(width, self.columns), cell(height, self.rows)]
    }

    /// Position and size of cell `index` (in reading order) inside a `size` sheet, distributing
    /// remainder pixels across cells so the sheet matches `size` exactly.
    pub fn cell_rect(&self, [width, height]: [u32; 2], index: u32) -> Result<([u32; 2], [u32; 2])> {
        ensure!(
            self.columns > 0 && self.rows > 0,
            "grid must have at least one column and row, got {}x{}",
            self.columns,
            self.rows
        );
        let capacity = self
            .columns
            .checked_mul(self.rows)
            .context("grid dimensions overflow")?;
        ensure!(
            index < capacity,
            "cell index {index} is out of bounds for {}x{} grid",
            self.columns,
            self.rows
        );
        let (x, w) = cell_span(width, self.columns, index % self.columns)?;
        let (y, h) = cell_span(height, self.rows, index / self.columns)?;
        Ok(([x, y], [w, h]))
    }
}

/// Start and length of cell `index` when `total` pixels are split into `count` cells with
/// separators in between.
fn cell_span(total: u32, count: u32, index: u32) -> Result<(u32, u32)> {
    ensure!(
        count > 0 && index < count,
        "invalid grid cell {index} for {count} cells"
    );
    let separators = (count - 1)
        .checked_mul(SEPARATOR_PX)
        .context("grid dimensions overflow")?;
    ensure!(
        total >= separators + count,
        "sheet dimension {total} is too small for {count} cells"
    );
    let usable = total - separators;
    let start = (u64::from(usable) * u64::from(index) / u64::from(count)) as u32;
    let end = (u64::from(usable) * u64::from(index + 1) / u64::from(count)) as u32;
    Ok((start + index * SEPARATOR_PX, end - start))
}

/// An image with the label to draw in its top-left corner. Labels support capitals, digits and the
/// characters of `t=0.00s`.
pub struct Frame {
    pub label: String,
    pub image: Image,
}

/// Tightly packed RGB8 pixels, top row first.
pub struct Image {
    size: [u32; 2],
    pixels: Vec<u8>,
}

/// Arranges frames in reading order into a sheet of exact dimensions `sheet_size`.
pub fn stitch(frames: Vec<Frame>, grid: Grid, sheet_size: [u32; 2]) -> Result<Image> {
    ensure!(!frames.is_empty(), "there are no frames to combine");
    ensure!(
        grid.columns > 0 && grid.rows > 0,
        "grid must have at least one column and row, got {}x{}",
        grid.columns,
        grid.rows
    );
    let capacity = grid
        .columns
        .checked_mul(grid.rows)
        .context("grid dimensions overflow")? as usize;
    ensure!(
        frames.len() <= capacity,
        "too many frames ({}) for {}x{} grid",
        frames.len(),
        grid.columns,
        grid.rows
    );
    // Validate that the sheet can fit all columns and rows before allocating.
    let _ = grid.cell_rect(sheet_size, 0)?;

    let mut sheet = Image::filled(sheet_size, EMPTY_CELL_COLOR);
    for (i, Frame { label, mut image }) in frames.into_iter().enumerate() {
        let (pos, expected_size) = grid.cell_rect(sheet_size, i as u32)?;
        ensure!(
            image.size == expected_size,
            "frame {i} has size {:?}, expected {:?}",
            image.size,
            expected_size
        );
        image.draw_label(&label);
        sheet.paste(&image, pos);
    }
    for column in 1..grid.columns {
        let x = cell_span(sheet_size[0], grid.columns, column)?.0 - SEPARATOR_PX;
        sheet.fill_rect([x, 0], [SEPARATOR_PX, sheet_size[1]], SEPARATOR_COLOR);
    }
    for row in 1..grid.rows {
        let y = cell_span(sheet_size[1], grid.rows, row)?.0 - SEPARATOR_PX;
        sheet.fill_rect([0, y], [sheet_size[0], SEPARATOR_PX], SEPARATOR_COLOR);
    }
    Ok(sheet)
}

/// Appends a horizontal 5-stop stress colorbar legend strip of height `strip_height` beneath
/// `views`.
pub fn append_stress_colorbar(views: &Image, strip_height: u32) -> Result<Image> {
    ensure!(strip_height > 0, "stress legend height must be positive");
    let width = views.size[0];
    let top_height = views.size[1];
    let mut out = Image::filled([width, top_height + strip_height], LABEL_BACKGROUND);
    out.paste(views, [0, 0]);
    out.fill_rect([0, top_height], [width, 1], SEPARATOR_COLOR);

    let inner_top = top_height + 1;
    let inner_h = strip_height.saturating_sub(1);
    let scale = if width >= 260 && inner_h >= GLYPH_HEIGHT * 2 + 4 {
        2
    } else {
        1
    };
    let left_label = "0%";
    let right_label = "100% YIELD";
    let left_w = text_width(left_label, scale);
    let right_w = text_width(right_label, scale);
    let pad_x = 4 * scale + 4;
    let gap = 4 * scale + 2;
    let text_h = GLYPH_HEIGHT * scale;
    let text_y = inner_top + inner_h.saturating_sub(text_h) / 2;

    let reserved = pad_x * 2 + left_w + right_w + gap * 2;
    let (bar_x, bar_w) = if width > reserved + 16 {
        out.draw_text(left_label, [pad_x, text_y], scale, LABEL_COLOR);
        out.draw_text(
            right_label,
            [width - pad_x - right_w, text_y],
            scale,
            LABEL_COLOR,
        );
        (pad_x + left_w + gap, width - reserved)
    } else {
        let margin = 4.min(width / 4);
        (margin, width.saturating_sub(margin * 2))
    };

    if bar_w >= 4 && inner_h >= 6 {
        let bar_h = (inner_h * 5 / 10).clamp(4, 14);
        let bar_y = inner_top + inner_h.saturating_sub(bar_h) / 2;
        out.fill_rect(
            [bar_x.saturating_sub(1), bar_y.saturating_sub(1)],
            [bar_w + 2, bar_h + 2],
            SEPARATOR_COLOR,
        );
        let denom = (bar_w - 1).max(1) as f32;
        for dx in 0..bar_w {
            let color = sample_stress_color(dx as f32 / denom);
            out.fill_rect([bar_x + dx, bar_y], [1, bar_h], color);
        }
    }

    Ok(out)
}

fn sample_stress_color(t: f32) -> [u8; 3] {
    let scaled = t.clamp(0.0, 1.0) * (STRESS_LEGEND_STOPS.len() - 1) as f32;
    let idx = (scaled.floor() as usize).min(STRESS_LEGEND_STOPS.len() - 2);
    let frac = scaled - idx as f32;
    let a = STRESS_LEGEND_STOPS[idx];
    let b = STRESS_LEGEND_STOPS[idx + 1];
    [
        (f32::from(a[0]) + (f32::from(b[0]) - f32::from(a[0])) * frac).round() as u8,
        (f32::from(a[1]) + (f32::from(b[1]) - f32::from(a[1])) * frac).round() as u8,
        (f32::from(a[2]) + (f32::from(b[2]) - f32::from(a[2])) * frac).round() as u8,
    ]
}

fn text_width(text: &str, scale: u32) -> u32 {
    let count = text.chars().count() as u32;
    if count == 0 {
        0
    } else {
        count * (GLYPH_WIDTH + 1) * scale - scale
    }
}

/// Distance from `p` to the segment from `a` to `b`.
fn segment_distance(p: Vec2, a: Vec2, b: Vec2) -> f32 {
    let along = b - a;
    let t = ((p - a).dot(along) / along.length_squared().max(1e-12)).clamp(0.0, 1.0);
    p.distance(a + along * t)
}

/// Vector shapes in pixel coordinates, with the origin in the top-left corner. Whatever lies
/// outside the image is left out.
impl Image {
    pub fn size(&self) -> [u32; 2] {
        self.size
    }

    /// Pixel position of world point `point` when the image shows the scene through `view_proj`.
    /// `None` for points behind the eye.
    pub fn project(&self, view_proj: &Mat4, point: Vec3) -> Option<Vec2> {
        self.clip_to_pixel(*view_proj * point.extend(1.0))
    }

    /// Pixel positions of the ends of the part of a world segment that lies beyond the near plane,
    /// in the order of `ends`. `None` when the whole segment is nearer than that.
    pub fn project_segment(&self, view_proj: &Mat4, ends: [Vec3; 2]) -> Option<[Vec2; 2]> {
        const MIN_W: f32 = 1e-5;
        let [a, b] = ends.map(|point| *view_proj * point.extend(1.0));
        let (mut start, mut end) = (0.0_f32, 1.0_f32);
        // Distances to each clip plane, negative on the hidden side.
        for (from, to) in [(a.z, b.z), (a.w - MIN_W, b.w - MIN_W)] {
            let crossing = from / (from - to);
            match (from < 0.0, to < 0.0) {
                (true, true) => return None,
                (true, false) => start = start.max(crossing),
                (false, true) => end = end.min(crossing),
                (false, false) => {}
            }
        }
        if start > end {
            return None;
        }
        Some([
            self.clip_to_pixel(a.lerp(b, start))?,
            self.clip_to_pixel(a.lerp(b, end))?,
        ])
    }

    fn clip_to_pixel(&self, clip: Vec4) -> Option<Vec2> {
        if clip.w <= 1e-6 {
            return None;
        }
        let ndc = clip.truncate().truncate() / clip.w;
        let size = Vec2::from(self.size.map(|v| v as f32));
        let pixel = Vec2::new(0.5 + 0.5 * ndc.x, 0.5 - 0.5 * ndc.y) * size;
        pixel.is_finite().then_some(pixel)
    }

    pub fn draw_line(&mut self, [a, b]: [Vec2; 2], width: f32, color: [u8; 3]) {
        let radius = 0.5 * width;
        self.fill_shape([a.min(b), a.max(b)], radius, color, |p| {
            segment_distance(p, a, b)
        });
    }

    /// Line of dashes with `[dash, gap]` lengths that starts with a dash at `a`.
    pub fn draw_dashed_line(
        &mut self,
        [a, b]: [Vec2; 2],
        width: f32,
        [dash, gap]: [f32; 2],
        color: [u8; 3],
    ) {
        let length = a.distance(b);
        let period = dash + gap;
        if length <= 0.0 || period <= 0.0 {
            return;
        }
        let dir = (b - a) / length;
        self.fill_shape([a.min(b), a.max(b)], 0.5 * width, color, |p| {
            let along = (p - a).dot(dir).clamp(0.0, length);
            let previous = (along / period).floor() * period;
            [previous, previous + period]
                .into_iter()
                .filter(|start| *start < length)
                .map(|start| {
                    let end = (start + dash).min(length);
                    segment_distance(p, a + dir * start, a + dir * end)
                })
                .fold(f32::INFINITY, f32::min)
        });
    }

    pub fn draw_disc(&mut self, center: Vec2, radius: f32, color: [u8; 3]) {
        self.fill_shape([center; 2], radius, color, |p| p.distance(center));
    }

    /// Circle outline of `width` pixels centered on `radius`.
    pub fn draw_ring(&mut self, center: Vec2, radius: f32, width: f32, color: [u8; 3]) {
        let reach = Vec2::splat(radius);
        let bounds = [center - reach, center + reach];
        self.fill_shape(bounds, 0.5 * width, color, |p| {
            (p.distance(center) - radius).abs()
        });
    }

    /// Filled triangle that points along the unit vector `dir`, widened by `outline` pixels on
    /// every side.
    pub fn draw_arrowhead(
        &mut self,
        tip: Vec2,
        dir: Vec2,
        length: f32,
        outline: f32,
        color: [u8; 3],
    ) {
        let base = tip - dir * length;
        let side = dir.perp() * (0.45 * length);
        let corners = [tip, base + side, base - side];
        let edges = [(0, 1), (1, 2), (2, 0)].map(|(i, j)| (corners[i], corners[j]));
        let min = corners.into_iter().fold(tip, Vec2::min);
        let max = corners.into_iter().fold(tip, Vec2::max);
        self.fill_shape([min, max], outline, color, |p| {
            let distance = edges
                .iter()
                .map(|&(a, b)| segment_distance(p, a, b))
                .fold(f32::INFINITY, f32::min);
            let sides = edges.map(|(a, b)| (b - a).perp_dot(p - a));
            let inside = sides.iter().all(|s| *s >= 0.0) || sides.iter().all(|s| *s <= 0.0);
            if inside { -distance } else { distance }
        });
    }

    /// Blends `color` over all pixels less than `radius` away from a shape, with smooth edges.
    /// `distance` is measured to the shape, which lies between `min` and `max`.
    fn fill_shape(
        &mut self,
        [min, max]: [Vec2; 2],
        radius: f32,
        color: [u8; 3],
        distance: impl Fn(Vec2) -> f32,
    ) {
        let size = Vec2::from(self.size.map(|v| v as f32));
        let first = (min - radius - 1.0).clamp(Vec2::ZERO, size).as_uvec2();
        let end = (max + radius + 2.0).clamp(Vec2::ZERO, size).as_uvec2();
        for y in first.y..end.y {
            for x in first.x..end.x {
                let center = Vec2::new(x as f32 + 0.5, y as f32 + 0.5);
                let coverage = (radius + 0.5 - distance(center)).clamp(0.0, 1.0);
                if coverage > 0.0 {
                    let target = self.row(x, y, 1);
                    for (value, new) in self.pixels[target].iter_mut().zip(color) {
                        let old = f32::from(*value);
                        *value = (old + (f32::from(new) - old) * coverage).round() as u8;
                    }
                }
            }
        }
    }
}

impl Image {
    fn filled(size: [u32; 2], color: [u8; 3]) -> Self {
        Self {
            size,
            pixels: color.repeat(size[0] as usize * size[1] as usize),
        }
    }

    /// Byte range of the `width` pixels that start at `(x, y)`.
    fn row(&self, x: u32, y: u32, width: u32) -> std::ops::Range<usize> {
        let start = (y as usize * self.size[0] as usize + x as usize) * 3;
        start..start + width as usize * 3
    }

    /// Copies all of `other`, which must fit at `(x, y)`.
    fn paste(&mut self, other: &Image, [x, y]: [u32; 2]) {
        let [width, height] = other.size;
        for row in 0..height {
            let target = self.row(x, y + row, width);
            self.pixels[target].copy_from_slice(&other.pixels[other.row(0, row, width)]);
        }
    }

    /// Fills a rectangle, leaving out what lies outside the image.
    fn fill_rect(&mut self, [x, y]: [u32; 2], [width, height]: [u32; 2], color: [u8; 3]) {
        let right = (x + width).min(self.size[0]);
        for row in y..(y + height).min(self.size[1]) {
            let target = self.row(x.min(right), row, right.saturating_sub(x));
            for pixel in self.pixels[target].as_chunks_mut::<3>().0 {
                pixel.copy_from_slice(&color);
            }
        }
    }

    fn draw_text(&mut self, text: &str, [left, top]: [u32; 2], scale: u32, color: [u8; 3]) {
        let advance = (GLYPH_WIDTH + 1) * scale;
        for (i, c) in text.chars().enumerate() {
            let x0 = left + i as u32 * advance;
            for (y, bits) in (0..).zip(glyph(c)) {
                for x in (0..GLYPH_WIDTH).filter(|x| bits >> (GLYPH_WIDTH - 1 - x) & 1 == 1) {
                    let corner = [x0 + x * scale, top + y * scale];
                    self.fill_rect(corner, [scale; 2], color);
                }
            }
        }
    }

    fn draw_label(&mut self, text: &str) {
        if text.is_empty() {
            return;
        }
        let scale = (self.size[1] / 180).clamp(1, 6);
        let margin = 3 * scale;
        let plate = [
            text_width(text, scale) + 2 * margin,
            GLYPH_HEIGHT * scale + 2 * margin,
        ];
        self.fill_rect([margin; 2], plate, LABEL_BACKGROUND);
        self.draw_text(text, [2 * margin; 2], scale, LABEL_COLOR);
    }

    /// Reads an RGB8 PNG.
    pub fn from_png(bytes: &[u8]) -> Result<Self> {
        let mut reader = png::Decoder::new(bytes).read_info()?;
        let mut pixels = vec![0; reader.output_buffer_size()];
        let info = reader.next_frame(&mut pixels)?;
        ensure!(
            (info.color_type, info.bit_depth) == (png::ColorType::Rgb, png::BitDepth::Eight),
            "expected an RGB8 image, got {:?} {:?}",
            info.color_type,
            info.bit_depth
        );
        Ok(Self {
            size: [info.width, info.height],
            pixels,
        })
    }

    pub fn to_png(&self) -> Result<Vec<u8>> {
        let mut bytes = Vec::new();
        let mut encoder = png::Encoder::new(&mut bytes, self.size[0], self.size[1]);
        encoder.set_color(png::ColorType::Rgb);
        encoder.set_depth(png::BitDepth::Eight);
        encoder.set_source_srgb(png::SrgbRenderingIntent::Perceptual);
        // Flat backgrounds and repeated grid lines compress best unfiltered.
        encoder.set_filter(png::FilterType::NoFilter);
        encoder.set_compression(png::Compression::Best);
        let mut writer = encoder.write_header()?;
        writer.write_image_data(&self.pixels)?;
        writer.finish()?;
        Ok(bytes)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame(size: [u32; 2], color: [u8; 3], label: &str) -> Frame {
        Frame {
            label: label.into(),
            image: Image::filled(size, color),
        }
    }

    impl Image {
        pub(crate) fn at(&self, x: u32, y: u32) -> [u8; 3] {
            self.pixels[self.row(x, y, 1)].try_into().unwrap()
        }
    }

    #[test]
    fn grids_are_square_or_one_column_wider() {
        for (count, columns, rows) in [(1, 1, 1), (2, 2, 1), (3, 2, 2), (4, 2, 2), (8, 3, 3)] {
            assert_eq!(Grid::for_count(count), Grid { columns, rows }, "{count}");
        }
        assert_eq!(Grid::for_count(4).default_height(1024), 768);
        assert_eq!(Grid::for_count(2).default_height(1024), 384);
    }

    #[test]
    fn frames_land_in_reading_order() {
        let colors = [[200, 0, 0], [0, 200, 0], [0, 0, 200]];
        let grid = Grid::for_count(3);
        let sheet_size = [402, 302];
        let cell = grid.cell_size(sheet_size);
        assert_eq!(cell, [200, 150]);
        let frames = colors.map(|color| frame(cell, color, "t=0.25s"));
        let sheet = stitch(frames.into(), grid, sheet_size).unwrap();
        assert_eq!(sheet.size, sheet_size);
        assert_eq!(sheet.at(190, 140), colors[0]);
        assert_eq!(sheet.at(392, 140), colors[1]);
        assert_eq!(sheet.at(190, 292), colors[2]);
        assert_eq!(sheet.at(392, 292), EMPTY_CELL_COLOR);
        assert_eq!(sheet.at(200, 10), SEPARATOR_COLOR);
        // Every used cell has a label plate, whose text stays inside of it.
        for corner in [[0, 0], [202, 0], [0, 152]] {
            assert_eq!(sheet.at(corner[0] + 4, corner[1] + 4), LABEL_BACKGROUND);
        }
        assert_eq!(sheet.at(206, 156), EMPTY_CELL_COLOR);
    }

    #[test]
    fn stitch_preserves_exact_non_divisible_dimensions() {
        let grid = Grid::for_count(8);
        let sheet_size = [1024, 768];
        let frames: Vec<Frame> = (0..8)
            .map(|i| {
                let (_, size) = grid.cell_rect(sheet_size, i).unwrap();
                frame(size, [i as u8 * 25, 100, 200], "t=1.00s")
            })
            .collect();
        let sheet = stitch(frames, grid, sheet_size).unwrap();
        assert_eq!(sheet.size, sheet_size);
        // The unused 9th cell at bottom-right stays filled with EMPTY_CELL_COLOR.
        assert_eq!(sheet.at(1020, 760), EMPTY_CELL_COLOR);
    }

    #[test]
    fn labels_are_clipped_to_tiny_frames() {
        let frames = vec![frame([16, 9], [9; 3], "t=12.34s")];
        let sheet = stitch(frames, Grid::for_count(1), [16, 9]).unwrap();
        assert_eq!(sheet.size, [16, 9]);
    }

    #[test]
    fn mixed_sizes_empty_and_invalid_grids_are_errors() {
        let one = || vec![frame([20, 20], [0; 3], "")];
        let mixed = || vec![frame([20, 20], [0; 3], ""), frame([21, 20], [0; 3], "")];
        let grid = |columns, rows| Grid { columns, rows };
        assert!(stitch(mixed(), grid(2, 1), [42, 20]).is_err());
        assert!(stitch(Vec::new(), grid(1, 1), [20, 20]).is_err());
        assert!(stitch(one(), grid(0, 1), [20, 20]).is_err());
        assert!(stitch(one(), grid(1, 0), [20, 20]).is_err());
        assert!(stitch(mixed(), grid(1, 1), [20, 20]).is_err());
        assert!(stitch(one(), grid(3, 3), [4, 4]).is_err());
    }

    #[test]
    fn labels_have_glyphs() {
        let used = "t=0123456789.s%YIELDSTEPISOFRONTBACKLEFTRIGHTTOPBOTTOM";
        assert!(used.chars().all(|c| glyph(c) != [0; 7]));
    }

    #[test]
    fn stress_colorbar_appends_strip_with_five_stop_gradient() {
        let base = Image::filled([640, 292], [200, 200, 200]);
        let combined = append_stress_colorbar(&base, STRESS_LEGEND_HEIGHT).unwrap();
        assert_eq!(combined.size, [640, 320]);
        assert_eq!(combined.at(10, 10), [200, 200, 200]);
        assert_eq!(combined.at(10, 292), SEPARATOR_COLOR);

        // Mid-row of the legend strip spans blue -> cyan -> green -> orange -> red left to right.
        let bar_y = 292 + STRESS_LEGEND_HEIGHT / 2;
        let bar_pixels: Vec<[u8; 3]> = (0..640).map(|x| combined.at(x, bar_y)).collect();
        let blue_x = bar_pixels
            .iter()
            .position(|&p| p == STRESS_LEGEND_STOPS[0])
            .expect("blue stop");
        let green_x = bar_pixels
            .iter()
            .position(|&p| p[1] > 205 && p[0] > 140 && p[2] < 80)
            .expect("green stop");
        let red_x = bar_pixels
            .iter()
            .position(|&p| p == STRESS_LEGEND_STOPS[4])
            .expect("red stop");
        assert!(blue_x < green_x && green_x < red_x);

        // Narrow widths degrade cleanly without panicking.
        let tiny = Image::filled([64, 36], [10, 20, 30]);
        let tiny_out = append_stress_colorbar(&tiny, STRESS_LEGEND_HEIGHT).unwrap();
        assert_eq!(tiny_out.size, [64, 64]);
    }

    #[test]
    fn png_round_trip_keeps_pixels() {
        let mut image = Image::filled([5, 3], [10, 20, 30]);
        image.fill_rect([1, 1], [2, 1], [200, 100, 0]);
        let read = Image::from_png(&image.to_png().unwrap()).unwrap();
        assert_eq!((read.size, read.pixels), (image.size, image.pixels));
    }

    #[test]
    fn world_points_project_to_pixels() {
        let image = Image::filled([200, 100], [0; 3]);
        // 40 x 20 mm seen from above, with +X right and +Y up.
        let view_proj = Mat4::orthographic_rh(-20.0, 20.0, -10.0, 10.0, -50.0, 50.0);
        for (point, pixel) in [
            ([0.0, 0.0, 0.0], [100.0, 50.0]),
            ([20.0, 10.0, 5.0], [200.0, 0.0]),
            ([-10.0, -5.0, 0.0], [50.0, 75.0]),
        ] {
            let projected = image.project(&view_proj, point.into()).unwrap();
            assert!(projected.distance(pixel.into()) < 1e-3, "{point:?}");
        }
        let perspective = Mat4::perspective_rh(1.0, 2.0, 0.1, 100.0);
        assert!(image.project(&perspective, Vec3::NEG_Z).is_some());
        assert_eq!(image.project(&perspective, Vec3::Z), None);
    }

    #[test]
    fn segments_are_clipped_at_the_near_plane() {
        const INK: [u8; 3] = [255, 0, 0];
        let mut image = Image::filled([200, 100], [0; 3]);
        let view_proj = Mat4::perspective_rh(1.0, 2.0, 0.1, 100.0);
        let ahead = Vec3::new(0.0, 0.0, -10.0);
        let behind = Vec3::new(4.0, 0.0, 10.0);
        assert_eq!(image.project(&view_proj, behind), None);

        // From the center, the line leaves the image on the right.
        let [from, to] = image.project_segment(&view_proj, [ahead, behind]).unwrap();
        assert!(from.distance(Vec2::new(100.0, 50.0)) < 1e-3, "{from}");
        assert!(to.x > 200.0 && (to.y - 50.0).abs() < 1e-2, "{to}");
        image.draw_line([from, to], 3.0, INK);
        assert_eq!([image.at(101, 50), image.at(199, 50)], [INK; 2]);
        assert_eq!(image.at(90, 50), [0; 3]);
        // The order of the ends is kept.
        let reversed = image.project_segment(&view_proj, [behind, ahead]).unwrap();
        assert!(reversed[0].distance(to) < 1.0 && reversed[1].distance(from) < 1e-3);

        // Between the eye and the near plane counts as hidden as well.
        let near = Vec3::new(0.0, 0.0, -0.05);
        assert_eq!(image.project_segment(&view_proj, [near, behind]), None);
        // Segments that are fully visible keep their ends.
        let other = Vec3::new(1.0, 1.0, -20.0);
        let whole = image.project_segment(&view_proj, [ahead, other]).unwrap();
        let ends = [ahead, other].map(|point| image.project(&view_proj, point).unwrap());
        assert_eq!(whole, ends);
    }

    #[test]
    fn shapes_cover_the_expected_pixels() {
        const INK: [u8; 3] = [255, 0, 0];
        const PAPER: [u8; 3] = [0; 3];
        let paper = || Image::filled([60, 40], PAPER);
        let row = [Vec2::new(10.0, 20.0), Vec2::new(50.0, 20.0)];

        let mut line = paper();
        line.draw_line(row, 4.0, INK);
        assert_eq!([line.at(30, 18), line.at(30, 21)], [INK; 2]);
        assert_eq!(
            [line.at(30, 16), line.at(30, 23), line.at(56, 20)],
            [PAPER; 3]
        );

        let mut dashed = paper();
        dashed.draw_dashed_line(row, 2.0, [6.0, 6.0], INK);
        assert_eq!([dashed.at(12, 20), dashed.at(24, 20)], [INK; 2]);
        assert_eq!([dashed.at(19, 20), dashed.at(31, 20)], [PAPER; 2]);

        let mut ring = paper();
        ring.draw_ring(Vec2::new(30.0, 20.0), 10.0, 3.0, INK);
        assert_eq!([ring.at(39, 20), ring.at(30, 10)], [INK; 2]);
        assert_eq!([ring.at(30, 20), ring.at(44, 20)], [PAPER; 2]);

        let mut disc = paper();
        disc.draw_disc(Vec2::new(30.0, 20.0), 5.0, INK);
        assert_eq!([disc.at(30, 20), disc.at(33, 20)], [INK; 2]);
        assert_eq!(disc.at(37, 20), PAPER);

        let mut head = paper();
        head.draw_arrowhead(Vec2::new(40.0, 20.0), Vec2::X, 20.0, 0.0, INK);
        assert_eq!([head.at(36, 20), head.at(22, 26)], [INK; 2]);
        assert_eq!(
            [head.at(43, 20), head.at(36, 26), head.at(17, 20)],
            [PAPER; 3]
        );
    }

    #[test]
    fn shapes_outside_the_image_are_clipped() {
        let mut image = Image::filled([20, 20], [0; 3]);
        let far = [Vec2::new(-1.0e4, 10.0), Vec2::new(1.0e4, 10.0)];
        image.draw_line(far, 2.0, [255; 3]);
        assert_eq!(image.at(5, 10), [255; 3]);
        assert_eq!(image.at(5, 2), [0; 3]);
        image.draw_dashed_line(
            [Vec2::splat(-90.0), Vec2::splat(-50.0)],
            2.0,
            [5.0; 2],
            [9; 3],
        );
        image.draw_disc(Vec2::new(500.0, 5.0), 3.0, [9; 3]);
        assert!(!image.pixels.contains(&9));
    }
}
