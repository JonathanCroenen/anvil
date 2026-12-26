//! Screen-space line art: orientation gizmo and stroke-font labels.

use crate::camera::OrbitCamera;
use bytemuck::{Pod, Zeroable};
use glam::{Vec2, Vec3};

/// A constant-width line. `p0` and `p1` are world mm for scene lines, and pixels from the
/// bottom-left corner (z unused) for overlay lines.
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Pod, Zeroable)]
pub(crate) struct LineInstance {
    pub p0: [f32; 3],
    pub p1: [f32; 3],
    /// sRGB color with straight alpha.
    pub color: [f32; 4],
    pub width_px: f32,
}

pub(crate) const AXIS_COLORS: [[f32; 4]; 3] = [
    [0.86, 0.20, 0.22, 1.0],
    [0.13, 0.60, 0.30, 1.0],
    [0.16, 0.42, 0.90, 1.0],
];
const TEXT_COLOR: [f32; 4] = [0.20, 0.24, 0.30, 1.0];
const GLYPH_WIDTH: f32 = 4.0;
const GLYPH_HEIGHT: f32 = 6.0;
const GLYPH_ADVANCE: f32 = 6.0;

/// Polylines on a 4 x 6 grid: two digits per point (x then y, y up), `|` between polylines.
fn glyph(c: char) -> &'static str {
    match c.to_ascii_uppercase() {
        'A' => "0004264440|0242",
        'B' => "00063645443303|3342413000",
        'C' => "46060040",
        'D' => "00062644422000",
        'E' => "46060040|0333",
        'F' => "460600|0333",
        'G' => "460600404323",
        'H' => "0006|4046|0343",
        'I' => "1030|1636|2026",
        'J' => "464130100102",
        'K' => "0006|460340",
        'L' => "060040",
        'M' => "0006234640",
        'N' => "00064046",
        'O' => "0006464000",
        'P' => "0006464303",
        'Q' => "0006464000|2240",
        'R' => "0006464303|2340",
        'S' | '5' => "460603434000",
        'T' => "0646|2620",
        'U' => "06004046",
        'V' => "062046",
        'W' => "0600234046",
        'X' => "0046|0640",
        'Y' => "062346|2320",
        'Z' => "06460040",
        '0' => "0006464000|0046",
        '1' => "152620|1030",
        '2' => "064643030040",
        '3' => "06464000|0343",
        '4' => "060343|4640",
        '6' => "460600404303",
        '7' => "064620",
        '8' => "0006464000|0343",
        '9' => "434606034340",
        '-' => "0343",
        '.' => "2021",
        _ => "",
    }
}

/// Appends `text` with its bottom-left corner at `origin` and capitals `height_px` tall.
fn push_text(
    out: &mut Vec<LineInstance>,
    text: &str,
    origin: Vec2,
    height_px: f32,
    width_px: f32,
    color: [f32; 4],
) {
    let unit = height_px / GLYPH_HEIGHT;
    for (i, c) in text.chars().enumerate() {
        let left = origin + Vec2::new(i as f32 * GLYPH_ADVANCE * unit, 0.0);
        for polyline in glyph(c).split('|') {
            let points: Vec<Vec2> = polyline
                .as_bytes()
                .as_chunks::<2>()
                .0
                .iter()
                .map(|p| left + Vec2::new(f32::from(p[0] - b'0'), f32::from(p[1] - b'0')) * unit)
                .collect();
            out.extend(points.windows(2).map(|w| LineInstance {
                p0: w[0].extend(0.0).to_array(),
                p1: w[1].extend(0.0).to_array(),
                color,
                width_px,
            }));
        }
    }
}

/// Width of `text` on the glyph grid.
fn text_width(text: &str) -> f32 {
    let gap = GLYPH_ADVANCE - GLYPH_WIDTH;
    (text.chars().count() as f32 * GLYPH_ADVANCE - gap).max(0.0)
}

/// Name of the view in the top-left corner of a view of `size` pixels, smaller if it is too long to
/// fit.
pub(crate) fn push_label(out: &mut Vec<LineInstance>, text: &str, size: [u32; 2], scale: f32) {
    let [width, height] = size.map(|v| v as f32);
    let margin = 14.0 * scale;
    let capitals = 13.0 * scale;
    let full_width = text_width(text) * capitals / GLYPH_HEIGHT;
    let fit = ((width - 2.0 * margin) / full_width).clamp(0.0, 1.0);
    let capitals = capitals * fit;
    let origin = Vec2::new(margin, height - margin - capitals);
    push_text(out, text, origin, capitals, 2.0 * scale * fit, TEXT_COLOR);
}

/// X/Y/Z orientation triad in the bottom-left corner.
pub(crate) fn push_gizmo(out: &mut Vec<LineInstance>, camera: &OrbitCamera, scale: f32) {
    let (right, up, back) = camera.basis();
    let origin = Vec2::splat(46.0 * scale);
    let arm = 26.0 * scale;
    let letter = 9.0 * scale;

    let mut axes = [(Vec3::X, 'X', 0), (Vec3::Y, 'Y', 1), (Vec3::Z, 'Z', 2)];
    axes.sort_by(|a, b| a.0.dot(back).total_cmp(&b.0.dot(back)));
    for (axis, name, index) in axes {
        let dir = Vec2::new(axis.dot(right), axis.dot(up));
        // Pointing straight at or away from the eye: there is no arm to draw.
        if dir.length() < 0.08 {
            continue;
        }
        let tip = origin + dir * arm;
        out.push(LineInstance {
            p0: origin.extend(0.0).to_array(),
            p1: tip.extend(0.0).to_array(),
            color: AXIS_COLORS[index],
            width_px: 2.6 * scale,
        });
        let glyph_center = 0.5 * letter * Vec2::new(GLYPH_WIDTH / GLYPH_HEIGHT, 1.0);
        let center = tip + dir.normalize() * 10.0 * scale;
        push_text(
            out,
            name.encode_utf8(&mut [0; 4]),
            center - glyph_center,
            letter,
            1.6 * scale,
            AXIS_COLORS[index],
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::camera::ViewPreset;

    #[test]
    fn view_names_have_glyphs_inside_the_cell() {
        let views = [
            ViewPreset::Iso,
            ViewPreset::Front,
            ViewPreset::Back,
            ViewPreset::Left,
            ViewPreset::Right,
            ViewPreset::Top,
            ViewPreset::Bottom,
            ViewPreset::Custom {
                eye: [1.0; 3],
                target: [0.0; 3],
            },
        ];
        for view in views {
            assert!(view.name().chars().all(|c| !glyph(c).is_empty()));
        }
        for c in ('A'..='Z').chain('0'..='9') {
            for polyline in glyph(c).split('|') {
                let bytes = polyline.as_bytes();
                assert!(bytes.len() >= 4 && bytes.len() % 2 == 0, "{c}");
                assert!(
                    bytes
                        .as_chunks::<2>()
                        .0
                        .iter()
                        .all(|p| (b'0'..=b'4').contains(&p[0]) && (b'0'..=b'6').contains(&p[1]))
                );
            }
        }
    }

    #[test]
    fn long_labels_shrink_to_fit() {
        let right_end = |text: &str, width: u32| {
            let mut lines = Vec::new();
            push_label(&mut lines, text, [width, 300], 1.0);
            let ends = lines.iter().flat_map(|l| [l.p0, l.p1]);
            assert!(ends.clone().all(|p| p[1] > 0.0 && p[1] <= 286.0));
            ends.map(|p| p[0]).fold(0.0, f32::max)
        };
        // Nine letters of 4 with gaps of 2, on a grid of 6 per 13 pixels.
        let full = 14.0 + 52.0 * 13.0 / 6.0;
        assert!((right_end("UNDERSIDE", 400) - full).abs() < 1e-3);
        assert!((right_end("UNDERSIDE", 100) - 86.0).abs() < 1e-3);
        assert_eq!(right_end("", 400), 0.0);
    }

    #[test]
    fn gizmo_skips_the_axis_along_the_view() {
        let mut camera = OrbitCamera::default();
        let has_color =
            |lines: &[LineInstance], i: usize| lines.iter().any(|l| l.color == AXIS_COLORS[i]);
        let mut lines = Vec::new();
        push_gizmo(&mut lines, &camera, 1.0);
        assert!((0..3).all(|i| has_color(&lines, i)));

        camera.set_view(&ViewPreset::Top);
        lines.clear();
        push_gizmo(&mut lines, &camera, 1.0);
        assert!(has_color(&lines, 0) && has_color(&lines, 1) && !has_color(&lines, 2));
    }
}
