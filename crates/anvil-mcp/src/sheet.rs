//! Combines rendered images into one labeled grid.

use anyhow::{Context, Result, ensure};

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

/// An RGB8 PNG with the label to draw in its top-left corner. Labels support the characters of
/// `t=0.00s`.
pub struct Frame {
    pub label: String,
    pub png: Vec<u8>,
}

/// Tightly packed RGB8 pixels, top row first.
struct Image {
    size: [u32; 2],
    pixels: Vec<u8>,
}

/// Arranges frames in reading order into a sheet of exact dimensions `sheet_size` and returns it
/// as a PNG.
pub fn stitch(frames: &[Frame], grid: Grid, sheet_size: [u32; 2]) -> Result<Vec<u8>> {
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
    for (i, frame) in frames.iter().enumerate() {
        let (pos, expected_size) = grid.cell_rect(sheet_size, i as u32)?;
        let mut image = decode(&frame.png)?;
        ensure!(
            image.size == expected_size,
            "frame {i} has size {:?}, expected {:?}",
            image.size,
            expected_size
        );
        image.draw_label(&frame.label);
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
    encode(&sheet)
}

/// Appends a horizontal 5-stop stress colorbar legend strip of height `strip_height` beneath a
/// rendered RGB8 PNG.
pub fn append_stress_colorbar(png: &[u8], strip_height: u32) -> Result<Vec<u8>> {
    ensure!(strip_height > 0, "stress legend height must be positive");
    let views = decode(png)?;
    let width = views.size[0];
    let top_height = views.size[1];
    let mut out = Image::filled([width, top_height + strip_height], LABEL_BACKGROUND);
    out.paste(&views, [0, 0]);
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

    encode(&out)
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
}

fn decode(bytes: &[u8]) -> Result<Image> {
    let mut reader = png::Decoder::new(bytes).read_info()?;
    let mut pixels = vec![0; reader.output_buffer_size()];
    let info = reader.next_frame(&mut pixels)?;
    ensure!(
        (info.color_type, info.bit_depth) == (png::ColorType::Rgb, png::BitDepth::Eight),
        "expected an RGB8 image, got {:?} {:?}",
        info.color_type,
        info.bit_depth
    );
    Ok(Image {
        size: [info.width, info.height],
        pixels,
    })
}

fn encode(image: &Image) -> Result<Vec<u8>> {
    let mut bytes = Vec::new();
    let mut encoder = png::Encoder::new(&mut bytes, image.size[0], image.size[1]);
    encoder.set_color(png::ColorType::Rgb);
    encoder.set_depth(png::BitDepth::Eight);
    encoder.set_source_srgb(png::SrgbRenderingIntent::Perceptual);
    // Flat backgrounds and repeated grid lines compress best unfiltered.
    encoder.set_filter(png::FilterType::NoFilter);
    encoder.set_compression(png::Compression::Best);
    let mut writer = encoder.write_header()?;
    writer.write_image_data(&image.pixels)?;
    writer.finish()?;
    Ok(bytes)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame(size: [u32; 2], color: [u8; 3], label: &str) -> Frame {
        Frame {
            label: label.into(),
            png: encode(&Image::filled(size, color)).unwrap(),
        }
    }

    impl Image {
        fn at(&self, x: u32, y: u32) -> [u8; 3] {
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
        let sheet = decode(&stitch(&frames, grid, sheet_size).unwrap()).unwrap();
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
        let sheet = decode(&stitch(&frames, grid, sheet_size).unwrap()).unwrap();
        assert_eq!(sheet.size, sheet_size);
        // The unused 9th cell at bottom-right stays filled with EMPTY_CELL_COLOR.
        assert_eq!(sheet.at(1020, 760), EMPTY_CELL_COLOR);
    }

    #[test]
    fn labels_are_clipped_to_tiny_frames() {
        let frames = [frame([16, 9], [9; 3], "t=12.34s")];
        let sheet = decode(&stitch(&frames, Grid::for_count(1), [16, 9]).unwrap()).unwrap();
        assert_eq!(sheet.size, [16, 9]);
    }

    #[test]
    fn mixed_sizes_empty_and_invalid_grids_are_errors() {
        let frames = [frame([20, 20], [0; 3], ""), frame([21, 20], [0; 3], "")];
        assert!(stitch(&frames, Grid::for_count(2), [42, 20]).is_err());
        assert!(stitch(&[], Grid::for_count(1), [20, 20]).is_err());
        let one = [frame([20, 20], [0; 3], "")];
        assert!(stitch(&one, Grid { columns: 0, rows: 1 }, [20, 20]).is_err());
        assert!(stitch(&one, Grid { columns: 1, rows: 0 }, [20, 20]).is_err());
        assert!(stitch(&frames, Grid { columns: 1, rows: 1 }, [20, 20]).is_err());
        assert!(stitch(&one, Grid { columns: 3, rows: 3 }, [4, 4]).is_err());
    }

    #[test]
    fn time_labels_have_glyphs() {
        assert!("t=0123456789.s%YIELD".chars().all(|c| glyph(c) != [0; 7]));
    }

    #[test]
    fn stress_colorbar_appends_strip_with_five_stop_gradient() {
        let base = encode(&Image::filled([640, 292], [200, 200, 200])).unwrap();
        let combined = decode(&append_stress_colorbar(&base, STRESS_LEGEND_HEIGHT).unwrap()).unwrap();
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
        let tiny = encode(&Image::filled([64, 36], [10, 20, 30])).unwrap();
        let tiny_out = decode(&append_stress_colorbar(&tiny, STRESS_LEGEND_HEIGHT).unwrap()).unwrap();
        assert_eq!(tiny_out.size, [64, 64]);
    }
}
