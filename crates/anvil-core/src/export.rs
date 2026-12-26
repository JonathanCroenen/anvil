use crate::mesh::MeshData;
use crate::types::{Assembly, Part, Pose};
use anyhow::{Context, Result, bail};
use schemars::JsonSchema;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::io::{Cursor, Write};
use std::path::Path;
use zip::ZipWriter;
use zip::write::SimpleFileOptions;

/// Default gap (mm) between parts when packing onto a print plate.
pub const DEFAULT_PRINT_SPACING_MM: f32 = 6.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "lowercase")]
pub enum ExportFormat {
    Stl,
    #[serde(rename = "3mf")]
    ThreeMf,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum ExportLayout {
    /// Keep parts in their designed assembled poses.
    #[default]
    Assembled,
    /// Drop every part flat onto `Z = 0` and shelf-pack side-by-side for direct slicing.
    Print,
}

/// Computes world poses that drop every selected part flat onto `Z = 0` (preserving its
/// orientation) and shelf-pack them side-by-side centered around the XY origin.
pub fn compute_print_layout_poses(
    assembly: &Assembly,
    include_payloads: bool,
    spacing_mm: f32,
) -> BTreeMap<String, Pose> {
    let spacing = if spacing_mm.is_finite() && spacing_mm >= 0.0 {
        spacing_mm
    } else {
        DEFAULT_PRINT_SPACING_MM
    };
    let mut items: Vec<(&Part, [f32; 3], [f32; 3])> = assembly
        .parts
        .iter()
        .filter(|p| include_payloads || !p.is_payload)
        .map(|p| {
            let bounds = p.mesh.transformed(p.initial_pose.to_mat4()).bounds();
            (p, bounds.min, bounds.size())
        })
        .collect();

    if items.is_empty() {
        return BTreeMap::new();
    }

    // Sort tallest-Y / largest footprint first for tidy shelf packing.
    items.sort_by(|a, b| {
        b.2[1]
            .total_cmp(&a.2[1])
            .then_with(|| b.2[0].total_cmp(&a.2[0]))
            .then_with(|| a.0.name.cmp(&b.0.name))
    });

    let total_area: f32 = items.iter().map(|(_, _, s)| (s[0] + spacing) * (s[1] + spacing)).sum();
    let max_width = items.iter().map(|(_, _, s)| s[0]).fold(0.0_f32, f32::max);
    let target_row_width = total_area.sqrt().max(max_width);

    let mut placements: Vec<(&Part, [f32; 3])> = Vec::with_capacity(items.len());
    let mut cursor_x = 0.0_f32;
    let mut cursor_y = 0.0_f32;
    let mut row_depth = 0.0_f32;
    let mut used_width = 0.0_f32;

    for (part, min_pt, size) in items {
        if cursor_x > 0.0 && cursor_x + size[0] > target_row_width {
            cursor_x = 0.0;
            cursor_y += row_depth + spacing;
            row_depth = 0.0;
        }
        let delta = [cursor_x - min_pt[0], cursor_y - min_pt[1], -min_pt[2]];
        placements.push((part, delta));
        cursor_x += size[0] + spacing;
        used_width = used_width.max(cursor_x - spacing);
        row_depth = row_depth.max(size[1]);
    }
    let used_depth = cursor_y + row_depth;
    let center_x = 0.5 * used_width;
    let center_y = 0.5 * used_depth;

    let mut poses = BTreeMap::new();
    for (part, delta) in placements {
        let mut pose = part.initial_pose;
        pose.position[0] += delta[0] - center_x;
        pose.position[1] += delta[1] - center_y;
        pose.position[2] += delta[2];
        poses.insert(part.name.clone(), pose);
    }
    poses
}

pub fn export_assembly(
    assembly: &Assembly,
    path: &Path,
    format: ExportFormat,
    include_payloads: bool,
) -> Result<usize> {
    export_assembly_with_layout(
        assembly,
        path,
        format,
        include_payloads,
        ExportLayout::Assembled,
        DEFAULT_PRINT_SPACING_MM,
    )
}

pub fn export_assembly_with_layout(
    assembly: &Assembly,
    path: &Path,
    format: ExportFormat,
    include_payloads: bool,
    layout: ExportLayout,
    spacing_mm: f32,
) -> Result<usize> {
    let bytes = match format {
        ExportFormat::Stl => {
            export_stl_bytes_with_layout(assembly, include_payloads, layout, spacing_mm)?
        }
        ExportFormat::ThreeMf => {
            export_threemf_bytes_with_layout(assembly, include_payloads, layout, spacing_mm)?
        }
    };
    if let Some(parent) = path.parent()
        && !parent.as_os_str().is_empty()
    {
        std::fs::create_dir_all(parent)?;
    }
    std::fs::write(path, &bytes).with_context(|| format!("failed writing {}", path.display()))?;
    Ok(bytes.len())
}

/// Writes binary STL combining all selected parts in world coordinates (mm).
pub fn export_stl_bytes(assembly: &Assembly, include_payloads: bool) -> Result<Vec<u8>> {
    export_stl_bytes_with_layout(
        assembly,
        include_payloads,
        ExportLayout::Assembled,
        DEFAULT_PRINT_SPACING_MM,
    )
}

/// Writes binary STL combining all selected parts using the requested export layout.
pub fn export_stl_bytes_with_layout(
    assembly: &Assembly,
    include_payloads: bool,
    layout: ExportLayout,
    spacing_mm: f32,
) -> Result<Vec<u8>> {
    let print_poses = matches!(layout, ExportLayout::Print)
        .then(|| compute_print_layout_poses(assembly, include_payloads, spacing_mm));
    let meshes: Vec<MeshData> = assembly
        .parts
        .iter()
        .filter(|p| include_payloads || !p.is_payload)
        .map(|p| {
            let pose = print_poses
                .as_ref()
                .and_then(|map| map.get(&p.name).copied())
                .unwrap_or(p.initial_pose);
            p.mesh.transformed(pose.to_mat4())
        })
        .collect();

    let total_tris: u32 = meshes.iter().try_fold(0u32, |acc, m| {
        let n = u32::try_from(m.indices.len())
            .map_err(|_| anyhow::anyhow!("STL triangle count exceeds u32::MAX"))?;
        acc.checked_add(n)
            .ok_or_else(|| anyhow::anyhow!("STL triangle count exceeds u32::MAX"))
    })?;
    let mut buf = Vec::with_capacity(84 + total_tris as usize * 50);

    let mut header = [0u8; 80];
    let label = format!("Anvil CAD binary STL - {}", assembly.name);
    let label_bytes = label.as_bytes();
    let n = label_bytes.len().min(80);
    header[..n].copy_from_slice(&label_bytes[..n]);
    buf.extend_from_slice(&header);
    buf.extend_from_slice(&total_tris.to_le_bytes());

    for mesh in &meshes {
        for &[i0, i1, i2] in &mesh.indices {
            let (Some(&v0), Some(&v1), Some(&v2)) = (
                mesh.positions.get(i0 as usize),
                mesh.positions.get(i1 as usize),
                mesh.positions.get(i2 as usize),
            ) else {
                bail!("STL export encountered out-of-bounds triangle vertex index");
            };
            for v in [v0, v1, v2] {
                if !v.iter().all(|c| c.is_finite()) {
                    bail!("STL export encountered non-finite vertex coordinate");
                }
            }
            let e1 = [
                f64::from(v1[0]) - f64::from(v0[0]),
                f64::from(v1[1]) - f64::from(v0[1]),
                f64::from(v1[2]) - f64::from(v0[2]),
            ];
            let e2 = [
                f64::from(v2[0]) - f64::from(v0[0]),
                f64::from(v2[1]) - f64::from(v0[1]),
                f64::from(v2[2]) - f64::from(v0[2]),
            ];
            let cx = e1[1] * e2[2] - e1[2] * e2[1];
            let cy = e1[2] * e2[0] - e1[0] * e2[2];
            let cz = e1[0] * e2[1] - e1[1] * e2[0];
            let len = (cx * cx + cy * cy + cz * cz).sqrt();
            let normal = if len > 1e-18 {
                [(cx / len) as f32, (cy / len) as f32, (cz / len) as f32]
            } else {
                [0.0, 0.0, 0.0]
            };
            for f in normal {
                buf.extend_from_slice(&f.to_le_bytes());
            }
            for v in [v0, v1, v2] {
                for f in v {
                    buf.extend_from_slice(&f.to_le_bytes());
                }
            }
            buf.extend_from_slice(&0u16.to_le_bytes());
        }
    }
    Ok(buf)
}

/// Writes a valid 3MF archive preserving individual named objects, materials, and sRGB colors.
pub fn export_threemf_bytes(assembly: &Assembly, include_payloads: bool) -> Result<Vec<u8>> {
    export_threemf_bytes_with_layout(
        assembly,
        include_payloads,
        ExportLayout::Assembled,
        DEFAULT_PRINT_SPACING_MM,
    )
}

/// Writes a valid 3MF archive using the requested export layout.
pub fn export_threemf_bytes_with_layout(
    assembly: &Assembly,
    include_payloads: bool,
    layout: ExportLayout,
    spacing_mm: f32,
) -> Result<Vec<u8>> {
    let print_poses = matches!(layout, ExportLayout::Print)
        .then(|| compute_print_layout_poses(assembly, include_payloads, spacing_mm));
    let mut cursor = Cursor::new(Vec::new());
    {
        let mut zip = ZipWriter::new(&mut cursor);
        let opts =
            SimpleFileOptions::default().compression_method(zip::CompressionMethod::Deflated);

        zip.start_file("[Content_Types].xml", opts)?;
        zip.write_all(
            br#"<?xml version="1.0" encoding="UTF-8"?>
<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">
  <Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>
  <Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>
</Types>
"#,
        )?;

        zip.start_file("_rels/.rels", opts)?;
        zip.write_all(
            br#"<?xml version="1.0" encoding="UTF-8"?>
<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">
  <Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>
</Relationships>
"#,
        )?;

        let parts: Vec<_> = assembly
            .parts
            .iter()
            .filter(|p| include_payloads || !p.is_payload)
            .collect();

        let mut xml = String::with_capacity(4096);
        xml.push_str("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n");
        xml.push_str("<model unit=\"millimeter\" xml:lang=\"en-US\" xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\">\n");
        xml.push_str(&format!(
            "  <metadata name=\"Application\">Anvil CAD</metadata>\n  <metadata name=\"Title\">{}</metadata>\n",
            escape_xml(&assembly.name)
        ));
        xml.push_str("  <resources>\n");
        if !parts.is_empty() {
            xml.push_str("    <basematerials id=\"1\">\n");
            for part in &parts {
                let r = (part.color[0].clamp(0.0, 1.0) * 255.0).round() as u8;
                let g = (part.color[1].clamp(0.0, 1.0) * 255.0).round() as u8;
                let b = (part.color[2].clamp(0.0, 1.0) * 255.0).round() as u8;
                xml.push_str(&format!(
                    "      <base name=\"{}\" displaycolor=\"#{:02X}{:02X}{:02X}\"/>\n",
                    escape_xml(&format!("{}_{}", part.name, part.material.name)),
                    r,
                    g,
                    b
                ));
            }
            xml.push_str("    </basematerials>\n");
        }

        for (idx, part) in parts.iter().enumerate() {
            let obj_id = idx + 2;
            let pose = print_poses
                .as_ref()
                .and_then(|map| map.get(&part.name).copied())
                .unwrap_or(part.initial_pose);
            let mesh = part.mesh.transformed(pose.to_mat4());
            let n_verts = mesh.positions.len();
            xml.push_str(&format!(
                "    <object id=\"{}\" name=\"{}\" type=\"model\" pid=\"1\" pindex=\"{}\">\n      <mesh>\n        <vertices>\n",
                obj_id,
                escape_xml(&part.name),
                idx
            ));
            for p in &mesh.positions {
                if !p.iter().all(|c| c.is_finite()) {
                    bail!("3MF export encountered non-finite vertex coordinate in '{}'", part.name);
                }
                xml.push_str(&format!(
                    "          <vertex x=\"{:.6}\" y=\"{:.6}\" z=\"{:.6}\"/>\n",
                    p[0], p[1], p[2]
                ));
            }
            xml.push_str("        </vertices>\n        <triangles>\n");
            for &[v1, v2, v3] in &mesh.indices {
                if v1 == v2 || v2 == v3 || v3 == v1 {
                    continue;
                }
                if v1 as usize >= n_verts || v2 as usize >= n_verts || v3 as usize >= n_verts {
                    bail!("3MF export encountered out-of-bounds triangle index in '{}'", part.name);
                }
                xml.push_str(&format!(
                    "          <triangle v1=\"{}\" v2=\"{}\" v3=\"{}\"/>\n",
                    v1, v2, v3
                ));
            }
            xml.push_str("        </triangles>\n      </mesh>\n    </object>\n");
        }
        xml.push_str("  </resources>\n  <build>\n");
        for idx in 0..parts.len() {
            xml.push_str(&format!("    <item objectid=\"{}\"/>\n", idx + 2));
        }
        xml.push_str("  </build>\n</model>\n");

        zip.start_file("3D/3dmodel.model", opts)?;
        zip.write_all(xml.as_bytes())?;
        zip.finish()?;
    }
    Ok(cursor.into_inner())
}

fn escape_xml(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for ch in s.chars() {
        // Strip characters forbidden in XML 1.0 (control chars except tab, LF, CR).
        if (ch < '\u{20}' && !matches!(ch, '\t' | '\n' | '\r')) || ch == '\u{FFFE}' || ch == '\u{FFFF}' {
            continue;
        }
        match ch {
            '&' => out.push_str("&amp;"),
            '<' => out.push_str("&lt;"),
            '>' => out.push_str("&gt;"),
            '"' => out.push_str("&quot;"),
            '\'' => out.push_str("&apos;"),
            other => out.push(other),
        }
    }
    out
}
