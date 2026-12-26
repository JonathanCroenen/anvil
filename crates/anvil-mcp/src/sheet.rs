//! Combines rendered images into one labeled grid.

use anyhow::{Context, Result, ensure};

const SEPARATOR_PX: u32 = 2;
const SEPARATOR_COLOR: [u8; 3] = [148, 158, 172];
const EMPTY_CELL_COLOR: [u8; 3] = [230, 234, 240];
const LABEL_BACKGROUND: [u8; 3] = [30, 41, 59];
const LABEL_COLOR: [u8; 3] = [248, 250, 252];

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
        't' => [0x08, 0x08, 0x1C, 0x08, 0x08, 0x09, 0x06],
        's' => [0x00, 0x00, 0x0E, 0x10, 0x0E, 0x01, 0x1E],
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
            (total.saturating_sub((count - 1) * SEPARATOR_PX) / count).max(1)
        };
        [cell(width, self.columns), cell(height, self.rows)]
    }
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

/// Arranges equally sized frames in reading order and returns the sheet as a PNG.
pub fn stitch(frames: &[Frame], grid: Grid) -> Result<Vec<u8>> {
    let mut sheet: Option<Image> = None;
    let mut cell = [0; 2];
    for (i, frame) in frames.iter().enumerate() {
        let mut image = decode(&frame.png)?;
        let sheet = sheet.get_or_insert_with(|| {
            cell = image.size;
            Image::filled(
                [
                    grid.columns * (cell[0] + SEPARATOR_PX) - SEPARATOR_PX,
                    grid.rows * (cell[1] + SEPARATOR_PX) - SEPARATOR_PX,
                ],
                SEPARATOR_COLOR,
            )
        });
        ensure!(image.size == cell, "frames differ in size");
        image.draw_label(&frame.label);
        sheet.paste(&image, grid_position(grid, cell, i as u32));
    }
    let mut sheet = sheet.context("there are no frames to combine")?;
    for i in frames.len() as u32..grid.columns * grid.rows {
        let blank = Image::filled(cell, EMPTY_CELL_COLOR);
        sheet.paste(&blank, grid_position(grid, cell, i));
    }
    encode(&sheet)
}

fn grid_position(grid: Grid, cell: [u32; 2], index: u32) -> [u32; 2] {
    [
        index % grid.columns * (cell[0] + SEPARATOR_PX),
        index / grid.columns * (cell[1] + SEPARATOR_PX),
    ]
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

    fn draw_label(&mut self, text: &str) {
        if text.is_empty() {
            return;
        }
        let scale = (self.size[1] / 180).clamp(1, 6);
        let advance = (GLYPH_WIDTH + 1) * scale;
        let margin = 3 * scale;
        let plate = [
            text.chars().count() as u32 * advance - scale + 2 * margin,
            GLYPH_HEIGHT * scale + 2 * margin,
        ];
        self.fill_rect([margin; 2], plate, LABEL_BACKGROUND);
        for (i, c) in text.chars().enumerate() {
            let left = 2 * margin + i as u32 * advance;
            for (y, bits) in (0..).zip(glyph(c)) {
                for x in (0..GLYPH_WIDTH).filter(|x| bits >> (GLYPH_WIDTH - 1 - x) & 1 == 1) {
                    let corner = [left + x * scale, 2 * margin + y * scale];
                    self.fill_rect(corner, [scale; 2], LABEL_COLOR);
                }
            }
        }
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
        let cell = grid.cell_size([402, 302]);
        assert_eq!(cell, [200, 150]);
        let frames = colors.map(|color| frame(cell, color, "t=0.25s"));
        let sheet = decode(&stitch(&frames, grid).unwrap()).unwrap();
        assert_eq!(sheet.size, [402, 302]);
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
    fn labels_are_clipped_to_tiny_frames() {
        let frames = [frame([16, 9], [9; 3], "t=12.34s")];
        let sheet = decode(&stitch(&frames, Grid::for_count(1)).unwrap()).unwrap();
        assert_eq!(sheet.size, [16, 9]);
    }

    #[test]
    fn mixed_sizes_and_empty_input_are_errors() {
        let frames = [frame([20, 20], [0; 3], ""), frame([21, 20], [0; 3], "")];
        assert!(stitch(&frames, Grid::for_count(2)).is_err());
        assert!(stitch(&[], Grid::for_count(0)).is_err());
    }

    #[test]
    fn time_labels_have_glyphs() {
        assert!("t=0123456789.s".chars().all(|c| glyph(c) != [0; 7]));
    }
}
