//! Importing external STL (binary and ASCII) and 3MF meshes as watertight [`Solid`]s.

use crate::geom::{self, Solid};
use anyhow::{Context, Result, anyhow, bail, ensure};
use glam::{DAffine3, DVec3};
use manifold3d::{ExecutionContext, Manifold, MeshGL64};
use std::collections::{HashMap, HashSet};
use std::fs::File;
use std::io::{Cursor, Read};
use std::path::PathBuf;
use zip::ZipArchive;

/// Maximum input file size accepted by `importStl` / `import3mf` (25 MiB).
pub const MAX_IMPORT_BYTES: u64 = 25 * 1024 * 1024;
/// Maximum decompressed XML size read from a 3MF archive (64 MiB), guarding against zip bombs.
const MAX_3MF_XML_BYTES: u64 = 64 * 1024 * 1024;
/// Default vertex welding tolerance in mm (`1e-5 mm`).
const DEFAULT_WELD_TOL_MM: f64 = 1e-5;
/// Smallest accepted vertex welding tolerance in mm.
const MIN_WELD_TOL_MM: f64 = 1e-7;
/// Largest accepted vertex welding tolerance in mm.
const MAX_WELD_TOL_MM: f64 = 1.0;
/// Largest coordinate magnitude accepted before accounting for `weld_tol_mm`.
const MAX_COORD_ABS: f64 = 1e12;
/// Maximum quantized integer magnitude safely representable in `i64` without saturation.
const MAX_QUANTIZED_ABS: f64 = 4.5e18;

/// Options controlling STL / 3MF mesh import scaling and vertex welding.
#[derive(Debug, Clone, Copy)]
pub struct ImportOptions {
    /// Uniform scale factor applied to imported coordinates (default `1.0`).
    pub scale: f64,
    /// Vertex welding grid size in mm (default `1e-5`, range `1e-7..=1.0`).
    pub weld_tol_mm: f64,
}

impl Default for ImportOptions {
    fn default() -> Self {
        Self {
            scale: 1.0,
            weld_tol_mm: DEFAULT_WELD_TOL_MM,
        }
    }
}

impl ImportOptions {
    pub fn validate(&self) -> Result<()> {
        ensure!(
            self.scale.is_finite() && self.scale > 0.0,
            "`scale` must be a finite number greater than 0, got {}",
            self.scale
        );
        ensure!(
            self.weld_tol_mm.is_finite()
                && (MIN_WELD_TOL_MM..=MAX_WELD_TOL_MM).contains(&self.weld_tol_mm),
            "`weld_tol_mm` must be between {MIN_WELD_TOL_MM:e} and {MAX_WELD_TOL_MM}, got {}",
            self.weld_tol_mm
        );
        Ok(())
    }
}
/// Maximum nesting depth for 3MF `<components>` references.
const MAX_3MF_COMPONENT_DEPTH: usize = 32;
/// 3MF core model relationship type URI.
const THREEMF_MODEL_REL_TYPE: &str =
    "http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel";

/// Expands a leading `~/` to the user's home directory and validates that the target is a
/// regular file within [`MAX_IMPORT_BYTES`], then reads its bytes.
fn read_import_file(raw_path: &str) -> Result<(PathBuf, Vec<u8>)> {
    ensure!(!raw_path.trim().is_empty(), "file path must not be empty");
    let resolved = expand_home(raw_path)?;
    let meta = std::fs::metadata(&resolved)
        .with_context(|| format!("could not open import file {:?}", resolved.display()))?;
    ensure!(
        meta.is_file(),
        "import path {:?} is not a regular file",
        resolved.display()
    );
    ensure!(
        meta.len() <= MAX_IMPORT_BYTES,
        "import file {:?} is {} bytes, exceeding the {} MiB limit",
        resolved.display(),
        meta.len(),
        MAX_IMPORT_BYTES / (1024 * 1024)
    );
    let file = File::open(&resolved)
        .with_context(|| format!("could not open import file {:?}", resolved.display()))?;
    let mut bytes = Vec::with_capacity(meta.len().min(MAX_IMPORT_BYTES) as usize);
    file.take(MAX_IMPORT_BYTES + 1)
        .read_to_end(&mut bytes)
        .with_context(|| format!("could not read import file {:?}", resolved.display()))?;
    ensure!(
        bytes.len() as u64 <= MAX_IMPORT_BYTES,
        "import file {:?} exceeded the {} MiB size limit while reading",
        resolved.display(),
        MAX_IMPORT_BYTES / (1024 * 1024)
    );
    Ok((resolved, bytes))
}

fn expand_home(raw: &str) -> Result<PathBuf> {
    if raw == "~" || raw.starts_with("~/") || raw.starts_with("~\\") {
        let home = std::env::var_os("HOME")
            .or_else(|| std::env::var_os("USERPROFILE"))
            .ok_or_else(|| anyhow!("cannot expand `~/` because HOME is not set"))?;
        let rest = raw.strip_prefix('~').unwrap_or("");
        let rest = rest
            .strip_prefix('/')
            .or_else(|| rest.strip_prefix('\\'))
            .unwrap_or(rest);
        Ok(if rest.is_empty() {
            PathBuf::from(home)
        } else {
            PathBuf::from(home).join(rest)
        })
    } else {
        Ok(PathBuf::from(raw))
    }
}

/// Welds coincident vertices on a configurable grid and builds a watertight [`Manifold`].
struct MeshBuilder {
    coord_scale: f64,
    weld_tol_mm: f64,
    weld_scale: f64,
    max_coord: f64,
    vert_map: HashMap<(i64, i64, i64), u64>,
    vert_props: Vec<f64>,
    tri_indices: Vec<u64>,
    tri_count: usize,
}

impl MeshBuilder {
    fn with_capacity(est_tris: usize, coord_scale: f64, weld_tol_mm: f64) -> Self {
        let est_tris = est_tris.min(geom::MAX_TRIANGLES);
        let est_verts = (est_tris / 2).max(16);
        let weld_scale = 1.0 / weld_tol_mm;
        let max_coord = MAX_COORD_ABS.min(MAX_QUANTIZED_ABS * weld_tol_mm);
        Self {
            coord_scale,
            weld_tol_mm,
            weld_scale,
            max_coord,
            vert_map: HashMap::with_capacity(est_verts),
            vert_props: Vec::with_capacity(est_verts * 3),
            tri_indices: Vec::with_capacity(est_tris * 3),
            tri_count: 0,
        }
    }

    fn scale_and_quantize(&self, raw: [f64; 3], label: &str) -> Result<([f64; 3], (i64, i64, i64))> {
        let p = [
            raw[0] * self.coord_scale,
            raw[1] * self.coord_scale,
            raw[2] * self.coord_scale,
        ];
        for c in p {
            ensure!(
                c.is_finite() && c.abs() <= self.max_coord,
                "{label}: scaled vertex coordinate {c} is not finite or exceeds ±{:.3e} mm at weld_tol_mm={:.3e}",
                self.max_coord,
                self.weld_tol_mm
            );
        }
        let key = (
            (p[0] * self.weld_scale).round() as i64,
            (p[1] * self.weld_scale).round() as i64,
            (p[2] * self.weld_scale).round() as i64,
        );
        Ok((p, key))
    }

    fn insert_vertex(&mut self, raw: [f64; 3], label: &str) -> Result<u64> {
        let (p, key) = self.scale_and_quantize(raw, label)?;
        if let Some(&idx) = self.vert_map.get(&key) {
            return Ok(idx);
        }
        let idx = (self.vert_props.len() / 3) as u64;
        self.vert_props.extend_from_slice(&p);
        self.vert_map.insert(key, idx);
        Ok(idx)
    }

    fn add_triangle(&mut self, p0: [f64; 3], p1: [f64; 3], p2: [f64; 3], label: &str) -> Result<()> {
        let i0 = self.insert_vertex(p0, label)?;
        let i1 = self.insert_vertex(p1, label)?;
        let i2 = self.insert_vertex(p2, label)?;
        if i0 == i1 || i1 == i2 || i2 == i0 {
            return Ok(());
        }
        self.tri_count += 1;
        ensure!(
            self.tri_count <= geom::MAX_TRIANGLES,
            "{label}: mesh exceeds the {} triangle limit",
            geom::MAX_TRIANGLES
        );
        self.tri_indices.extend_from_slice(&[i0, i1, i2]);
        Ok(())
    }

    fn finish(self, exec: &ExecutionContext, label: &str) -> Result<Manifold> {
        ensure!(!exec.is_cancelled(), "the script ran out of time");
        ensure!(
            self.tri_count > 0,
            "{label}: mesh contains no non-degenerate triangles"
        );
        let meshgl = MeshGL64::new(&self.vert_props, 3, &self.tri_indices)
            .map_err(|e| anyhow!("{label}: invalid mesh data ({e})"))?;

        let manifold = match Manifold::from_meshgl64_with_context(exec, &meshgl) {
            Ok(m) => m,
            Err(first_err) => {
                ensure!(!exec.is_cancelled(), "the script ran out of time");
                // Fall back to Manifold's edge-weld pass in case coincident vertices straddled a
                // quantization boundary.
                let merged = meshgl.merge(self.weld_tol_mm);
                Manifold::from_meshgl64_with_context(exec, &merged).map_err(|_| {
                    anyhow!(
                        "{label}: mesh is not a valid watertight manifold ({first_err}); repair open edges, self-intersections, or non-manifold faces before importing"
                    )
                })?
            }
        };

        ensure!(
            !manifold.is_empty() && manifold.num_tri() > 0,
            "{label}: imported mesh produced an empty solid"
        );
        ensure!(
            manifold.volume() > 0.0,
            "{label}: imported mesh has non-positive volume ({:.4}); verify outward triangle winding",
            manifold.volume()
        );
        Ok(manifold)
    }
}

// ── STL import ──────────────────────────────────────────────────────

/// Imports a binary or ASCII STL file as a watertight [`Solid`].
pub fn import_stl(path: &str, opts: &ImportOptions, exec: &ExecutionContext) -> Result<Solid> {
    opts.validate()?;
    let (resolved, bytes) = read_import_file(path)?;
    let label = format!("importStl({:?})", resolved.display());
    let manifold = parse_stl(&bytes, opts, exec, &label)?;
    Ok(Solid::from(manifold))
}

fn parse_stl(
    bytes: &[u8],
    opts: &ImportOptions,
    exec: &ExecutionContext,
    label: &str,
) -> Result<Manifold> {
    ensure!(!bytes.is_empty(), "{label}: STL file is empty");
    let exact_binary = is_exact_binary_stl(bytes);
    let looks_ascii = looks_like_ascii_stl(bytes);

    if looks_ascii && exact_binary {
        // Rare coincidence where an ASCII STL has the exact length implied by bytes[80..84].
        if let Ok(text) = std::str::from_utf8(bytes)
            && let Ok(m) = parse_ascii_stl(text, opts, exec, label)
        {
            return Ok(m);
        }
        return parse_binary_stl(bytes, opts, exec, label);
    }
    if looks_ascii {
        let text = std::str::from_utf8(bytes)
            .map_err(|_| anyhow!("{label}: ASCII STL is not valid UTF-8"))?;
        return parse_ascii_stl(text, opts, exec, label);
    }
    if exact_binary {
        return parse_binary_stl(bytes, opts, exec, label);
    }

    if let Ok(text) = std::str::from_utf8(bytes)
        && starts_with_solid_keyword(text)
    {
        return parse_ascii_stl(text, opts, exec, label);
    }
    if bytes.len() < 84 {
        bail!(
            "{label}: file is too small ({} bytes) to be a valid binary or ASCII STL",
            bytes.len()
        );
    }
    let tri_count = u32::from_le_bytes([bytes[80], bytes[81], bytes[82], bytes[83]]);
    let expected = 84u64 + u64::from(tri_count) * 50;
    bail!(
        "{label}: binary STL size mismatch: header declares {tri_count} triangles ({expected} bytes), got {} bytes",
        bytes.len()
    );
}

fn is_exact_binary_stl(bytes: &[u8]) -> bool {
    if bytes.len() < 84 {
        return false;
    }
    let tri_count = u32::from_le_bytes([bytes[80], bytes[81], bytes[82], bytes[83]]);
    let expected = 84u64 + u64::from(tri_count) * 50;
    bytes.len() as u64 == expected
}

fn starts_with_solid_keyword(text: &str) -> bool {
    let trimmed = text.trim_start_matches(|c: char| c.is_ascii_whitespace() || c == '\u{feff}');
    let Some(rest) = trimmed
        .get(..5)
        .filter(|prefix| prefix.eq_ignore_ascii_case("solid"))
        .map(|_| &trimmed[5..])
    else {
        return false;
    };
    rest.is_empty() || rest.starts_with(|c: char| c.is_ascii_whitespace())
}

fn looks_like_ascii_stl(bytes: &[u8]) -> bool {
    if bytes.contains(&0) {
        return false;
    }
    let Ok(text) = std::str::from_utf8(bytes) else {
        return false;
    };
    if !starts_with_solid_keyword(text) {
        return false;
    }
    // Confirm the body looks like ASCII STL lines rather than a binary header that happens to
    // begin with "solid ".
    let lower_sample = &text[..text.len().min(4096)];
    lower_sample
        .lines()
        .skip(1)
        .map(str::trim)
        .filter(|l| !l.is_empty())
        .take(4)
        .any(|line| {
            let kw = line.split_ascii_whitespace().next().unwrap_or("");
            kw.eq_ignore_ascii_case("facet") || kw.eq_ignore_ascii_case("endsolid")
        })
}

fn parse_binary_stl(
    bytes: &[u8],
    opts: &ImportOptions,
    exec: &ExecutionContext,
    label: &str,
) -> Result<Manifold> {
    ensure!(bytes.len() >= 84, "{label}: truncated binary STL header");
    let tri_count = u32::from_le_bytes([bytes[80], bytes[81], bytes[82], bytes[83]]) as usize;
    ensure!(tri_count > 0, "{label}: binary STL contains 0 triangles");
    ensure!(
        tri_count <= geom::MAX_TRIANGLES,
        "{label}: binary STL has {tri_count} triangles (limit {})",
        geom::MAX_TRIANGLES
    );
    let expected = 84u64 + (tri_count as u64) * 50;
    ensure!(
        bytes.len() as u64 == expected,
        "{label}: binary STL size mismatch: expected {expected} bytes for {tri_count} triangles, got {} bytes",
        bytes.len()
    );

    let mut builder = MeshBuilder::with_capacity(tri_count, opts.scale, opts.weld_tol_mm);
    let read_vec3 = |chunk: &[u8]| -> [f64; 3] {
        [
            f64::from(f32::from_le_bytes([chunk[0], chunk[1], chunk[2], chunk[3]])),
            f64::from(f32::from_le_bytes([chunk[4], chunk[5], chunk[6], chunk[7]])),
            f64::from(f32::from_le_bytes([chunk[8], chunk[9], chunk[10], chunk[11]])),
        ]
    };

    for i in 0..tri_count {
        if i % 4096 == 0 && exec.is_cancelled() {
            bail!("the script ran out of time");
        }
        let base = 84 + i * 50;
        let v0 = read_vec3(&bytes[base + 12..base + 24]);
        let v1 = read_vec3(&bytes[base + 24..base + 36]);
        let v2 = read_vec3(&bytes[base + 36..base + 48]);
        builder.add_triangle(v0, v1, v2, label)?;
    }
    builder.finish(exec, label)
}

fn parse_ascii_stl(
    text: &str,
    opts: &ImportOptions,
    exec: &ExecutionContext,
    label: &str,
) -> Result<Manifold> {
    let mut builder = MeshBuilder::with_capacity(256, opts.scale, opts.weld_tol_mm);
    let mut saw_solid = false;
    let mut in_solid = false;
    let mut in_facet = false;
    let mut in_loop = false;
    let mut facet_verts: Vec<[f64; 3]> = Vec::with_capacity(3);

    for (line_idx, raw_line) in text.lines().enumerate() {
        if line_idx % 4096 == 0 && exec.is_cancelled() {
            bail!("the script ran out of time");
        }
        let line = raw_line.trim_matches(|c: char| c.is_ascii_whitespace() || c == '\u{feff}');
        if line.is_empty() {
            continue;
        }
        let mut tokens = line.split_ascii_whitespace();
        let kw = tokens.next().unwrap_or("");
        let line_no = line_idx + 1;

        if kw.eq_ignore_ascii_case("solid") {
            ensure!(
                !in_solid,
                "{label}: unexpected `solid` inside another solid at line {line_no}"
            );
            saw_solid = true;
            in_solid = true;
        } else if kw.eq_ignore_ascii_case("endsolid") {
            ensure!(
                in_solid && !in_facet && !in_loop,
                "{label}: unexpected `endsolid` at line {line_no}"
            );
            in_solid = false;
        } else if kw.eq_ignore_ascii_case("facet") {
            ensure!(
                in_solid && !in_facet,
                "{label}: unexpected `facet` at line {line_no}"
            );
            in_facet = true;
            facet_verts.clear();
        } else if kw.eq_ignore_ascii_case("outer") {
            let next = tokens.next().unwrap_or("");
            ensure!(
                in_facet && !in_loop && next.eq_ignore_ascii_case("loop"),
                "{label}: malformed `outer loop` at line {line_no}"
            );
            in_loop = true;
        } else if kw.eq_ignore_ascii_case("vertex") {
            ensure!(
                in_loop,
                "{label}: `vertex` outside `outer loop` at line {line_no}"
            );
            let coords: Vec<&str> = tokens.collect();
            ensure!(
                coords.len() == 3,
                "{label}: expected 3 coordinates after `vertex` at line {line_no}, got {}",
                coords.len()
            );
            let mut p = [0.0f64; 3];
            for (slot, s) in p.iter_mut().zip(coords) {
                *slot = s.parse::<f64>().map_err(|_| {
                    anyhow!("{label}: invalid vertex coordinate {s:?} at line {line_no}")
                })?;
            }
            facet_verts.push(p);
        } else if kw.eq_ignore_ascii_case("endloop") {
            ensure!(
                in_loop,
                "{label}: unexpected `endloop` at line {line_no}"
            );
            in_loop = false;
        } else if kw.eq_ignore_ascii_case("endfacet") {
            ensure!(
                in_facet && !in_loop,
                "{label}: unexpected `endfacet` at line {line_no}"
            );
            ensure!(
                facet_verts.len() == 3,
                "{label}: facet ending at line {line_no} has {} vertices (expected 3)",
                facet_verts.len()
            );
            builder.add_triangle(facet_verts[0], facet_verts[1], facet_verts[2], label)?;
            facet_verts.clear();
            in_facet = false;
        } else {
            bail!("{label}: unexpected keyword {kw:?} in ASCII STL at line {line_no}");
        }
    }

    ensure!(saw_solid, "{label}: ASCII STL missing `solid` header");
    ensure!(
        !in_facet && !in_loop,
        "{label}: ASCII STL ended inside an unclosed facet"
    );
    builder.finish(exec, label)
}

// ── 3MF import ──────────────────────────────────────────────────────

/// Imports a 3MF archive, unioning its build objects (with transforms) into a watertight [`Solid`].
pub fn import_3mf(path: &str, opts: &ImportOptions, exec: &ExecutionContext) -> Result<Solid> {
    let mut parts = import_3mf_parts_labeled(path, opts, exec, "import3mf")?;
    let combined = if parts.len() == 1 {
        parts.pop().unwrap().1
    } else {
        let solids: Vec<Solid> = parts.into_iter().map(|(_, s)| s).collect();
        Solid::union_all(&solids)
    };
    ensure!(
        !combined.is_empty(),
        "import3mf({path:?}): 3MF union produced an empty solid"
    );
    Ok(combined)
}

/// Imports a 3MF archive as separate named [`Solid`] parts (one per build item / model object).
pub fn import_3mf_parts(
    path: &str,
    opts: &ImportOptions,
    exec: &ExecutionContext,
) -> Result<Vec<(String, Solid)>> {
    import_3mf_parts_labeled(path, opts, exec, "import3mfParts")
}

fn import_3mf_parts_labeled(
    path: &str,
    opts: &ImportOptions,
    exec: &ExecutionContext,
    fn_name: &str,
) -> Result<Vec<(String, Solid)>> {
    opts.validate()?;
    let (resolved, bytes) = read_import_file(path)?;
    let label = format!("{fn_name}({:?})", resolved.display());
    let mut archive = ZipArchive::new(Cursor::new(bytes))
        .with_context(|| format!("{label}: file is not a valid 3MF ZIP archive"))?;

    let model_path = locate_3mf_model_path(&mut archive)?;
    let mut model_cache: HashMap<String, Parsed3mfModel> = HashMap::new();
    let main_model = load_3mf_model(&mut archive, &model_path, opts.scale, exec, &label)?;
    model_cache.insert(model_path.clone(), main_model);

    let main_items: Vec<(String, DAffine3)> = {
        let model = &model_cache[&model_path];
        if !model.build_items.is_empty() {
            model
                .build_items
                .iter()
                .map(|item| (item.object_id.clone(), item.transform))
                .collect()
        } else {
            model
                .object_order
                .iter()
                .filter_map(|id| {
                    let obj = &model.objects[id];
                    let is_model_type = obj
                        .object_type
                        .as_deref()
                        .is_none_or(|t| t.eq_ignore_ascii_case("model"));
                    (is_model_type && obj.mesh.is_some()).then(|| (id.clone(), DAffine3::IDENTITY))
                })
                .collect()
        }
    };

    ensure!(
        !main_items.is_empty(),
        "{label}: 3MF model contains no build items or mesh objects"
    );

    let mut manifold_cache: HashMap<(String, String), Manifold> = HashMap::new();
    let mut named_parts: Vec<(String, Solid)> = Vec::new();
    let mut used_names: HashSet<String> = HashSet::new();
    let mut total_tris: usize = 0;

    for (object_id, transform) in main_items {
        let base_name = model_cache[&model_path]
            .objects
            .get(&object_id)
            .and_then(|o| o.name.as_deref())
            .map(str::trim)
            .filter(|n| !n.is_empty())
            .map(str::to_string)
            .unwrap_or_else(|| format!("object_{object_id}"));
        let mut item_solids: Vec<Solid> = Vec::new();
        instantiate_3mf_object(
            &mut archive,
            &mut model_cache,
            &mut manifold_cache,
            &model_path,
            &object_id,
            transform,
            0,
            opts,
            exec,
            &label,
            &mut item_solids,
            &mut total_tris,
        )?;
        if item_solids.is_empty() {
            continue;
        }
        let part_solid = if item_solids.len() == 1 {
            item_solids.pop().unwrap()
        } else {
            Solid::union_all(&item_solids)
        };
        if part_solid.is_empty() {
            continue;
        }
        let name = unique_part_name(&base_name, &mut used_names);
        named_parts.push((name, part_solid));
    }

    ensure!(
        !named_parts.is_empty(),
        "{label}: 3MF build produced no solid geometry"
    );
    Ok(named_parts)
}

fn unique_part_name(base: &str, used: &mut HashSet<String>) -> String {
    if used.insert(base.to_string()) {
        return base.to_string();
    }
    let mut suffix = 2usize;
    loop {
        let candidate = format!("{base}_{suffix}");
        if used.insert(candidate.clone()) {
            return candidate;
        }
        suffix += 1;
    }
}

#[allow(clippy::too_many_arguments)]
fn instantiate_3mf_object(
    archive: &mut ZipArchive<Cursor<Vec<u8>>>,
    model_cache: &mut HashMap<String, Parsed3mfModel>,
    manifold_cache: &mut HashMap<(String, String), Manifold>,
    model_path: &str,
    object_id: &str,
    transform: DAffine3,
    depth: usize,
    opts: &ImportOptions,
    exec: &ExecutionContext,
    label: &str,
    out: &mut Vec<Solid>,
    total_tris: &mut usize,
) -> Result<()> {
    ensure!(!exec.is_cancelled(), "the script ran out of time");
    ensure!(
        depth <= MAX_3MF_COMPONENT_DEPTH,
        "{label}: 3MF component hierarchy exceeds depth {MAX_3MF_COMPONENT_DEPTH} (possible cycle)"
    );

    if !model_cache.contains_key(model_path) {
        let loaded = load_3mf_model(archive, model_path, opts.scale, exec, label)?;
        model_cache.insert(model_path.to_string(), loaded);
    }

    let (has_mesh, components) = {
        let model = &model_cache[model_path];
        let obj = model.objects.get(object_id).ok_or_else(|| {
            anyhow!("{label}: 3MF references missing object id {object_id:?} in {model_path:?}")
        })?;
        (obj.mesh.is_some(), obj.components.clone())
    };

    if has_mesh {
        let cache_key = (model_path.to_string(), object_id.to_string());
        let manifold = if let Some(cached) = manifold_cache.get(&cache_key) {
            cached.clone()
        } else {
            let model = &model_cache[model_path];
            let mesh = model.objects[object_id].mesh.as_ref().unwrap();
            let obj_label = format!("{label} object {object_id:?}");
            let m = build_3mf_mesh(mesh, opts.weld_tol_mm, exec, &obj_label)?;
            manifold_cache.insert(cache_key, m.clone());
            m
        };
        *total_tris = total_tris.saturating_add(manifold.num_tri());
        ensure!(
            *total_tris <= geom::MAX_TRIANGLES,
            "{label}: 3MF exceeds the {} triangle limit",
            geom::MAX_TRIANGLES
        );
        let solid = if transform == DAffine3::IDENTITY {
            Solid::from(manifold)
        } else {
            Solid::from(manifold).transform(&transform)
        };
        out.push(solid);
    }

    for comp in components {
        let target_model = comp
            .path
            .as_deref()
            .map(normalize_zip_path)
            .unwrap_or_else(|| model_path.to_string());
        let combined_xform = transform * comp.transform;
        instantiate_3mf_object(
            archive,
            model_cache,
            manifold_cache,
            &target_model,
            &comp.object_id,
            combined_xform,
            depth + 1,
            opts,
            exec,
            label,
            out,
            total_tris,
        )?;
    }

    Ok(())
}

fn build_3mf_mesh(
    mesh: &Raw3mfMesh,
    weld_tol_mm: f64,
    exec: &ExecutionContext,
    label: &str,
) -> Result<Manifold> {
    let mut builder = MeshBuilder::with_capacity(mesh.triangles.len(), 1.0, weld_tol_mm);
    for (idx, &[v1, v2, v3]) in mesh.triangles.iter().enumerate() {
        if idx % 4096 == 0 && exec.is_cancelled() {
            bail!("the script ran out of time");
        }
        let Some(&p0) = mesh.vertices.get(v1) else {
            bail!(
                "{label}: triangle {idx} vertex index v1={v1} out of bounds (vertices: {})",
                mesh.vertices.len()
            );
        };
        let Some(&p1) = mesh.vertices.get(v2) else {
            bail!(
                "{label}: triangle {idx} vertex index v2={v2} out of bounds (vertices: {})",
                mesh.vertices.len()
            );
        };
        let Some(&p2) = mesh.vertices.get(v3) else {
            bail!(
                "{label}: triangle {idx} vertex index v3={v3} out of bounds (vertices: {})",
                mesh.vertices.len()
            );
        };
        builder.add_triangle(p0, p1, p2, label)?;
    }
    builder.finish(exec, label)
}

fn normalize_zip_path(raw: &str) -> String {
    let replaced = raw.replace('\\', "/");
    let stripped = replaced.trim_start_matches('/');
    stripped.strip_prefix("./").unwrap_or(stripped).to_string()
}

fn find_zip_entry_name(archive: &ZipArchive<Cursor<Vec<u8>>>, target: &str) -> Option<String> {
    let normalized = normalize_zip_path(target);
    for name in archive.file_names() {
        if name == normalized {
            return Some(name.to_string());
        }
    }
    for name in archive.file_names() {
        if normalize_zip_path(name).eq_ignore_ascii_case(&normalized) {
            return Some(name.to_string());
        }
    }
    None
}

fn read_zip_entry_string(
    archive: &mut ZipArchive<Cursor<Vec<u8>>>,
    target: &str,
    max_bytes: u64,
    label: &str,
) -> Result<String> {
    let exact = find_zip_entry_name(archive, target)
        .ok_or_else(|| anyhow!("{label}: archive is missing {target:?}"))?;
    let entry = archive
        .by_name(&exact)
        .with_context(|| format!("{label}: failed to open {exact:?} in 3MF archive"))?;
    let mut buf = Vec::new();
    entry
        .take(max_bytes + 1)
        .read_to_end(&mut buf)
        .with_context(|| format!("{label}: failed to read {exact:?} in 3MF archive"))?;
    ensure!(
        buf.len() as u64 <= max_bytes,
        "{label}: decompressed entry {exact:?} exceeds the {} MiB limit",
        max_bytes / (1024 * 1024)
    );
    String::from_utf8(buf).map_err(|_| anyhow!("{label}: {exact:?} is not valid UTF-8"))
}

fn locate_3mf_model_path(archive: &mut ZipArchive<Cursor<Vec<u8>>>) -> Result<String> {
    if let Ok(rels_xml) = read_zip_entry_string(archive, "_rels/.rels", 1024 * 1024, "3MF") {
        for tag in XmlTagIter::new(&rels_xml) {
            if let XmlTag::Start { name, attrs, .. } = tag
                && name.eq_ignore_ascii_case("Relationship")
            {
                let rel_type = attrs
                    .iter()
                    .find(|(k, _)| k.eq_ignore_ascii_case("Type"))
                    .map(|(_, v)| v.as_str());
                let target = attrs
                    .iter()
                    .find(|(k, _)| k.eq_ignore_ascii_case("Target"))
                    .map(|(_, v)| v.as_str());
                if let (Some(ty), Some(tgt)) = (rel_type, target)
                    && (ty.eq_ignore_ascii_case(THREEMF_MODEL_REL_TYPE)
                        || ty.to_ascii_lowercase().ends_with("/3dmodel"))
                {
                    let normalized = normalize_zip_path(tgt);
                    if let Some(found) = find_zip_entry_name(archive, &normalized) {
                        return Ok(found);
                    }
                }
            }
        }
    }
    if let Some(found) = find_zip_entry_name(archive, "3D/3dmodel.model") {
        return Ok(found);
    }
    for name in archive.file_names() {
        if name.to_ascii_lowercase().ends_with(".model") {
            return Ok(name.to_string());
        }
    }
    bail!("3MF archive does not contain a .model file (expected 3D/3dmodel.model)")
}

struct Raw3mfMesh {
    vertices: Vec<[f64; 3]>,
    triangles: Vec<[usize; 3]>,
}

#[derive(Clone)]
struct Component3mf {
    object_id: String,
    path: Option<String>,
    transform: DAffine3,
}

struct Object3mf {
    name: Option<String>,
    object_type: Option<String>,
    mesh: Option<Raw3mfMesh>,
    components: Vec<Component3mf>,
}

struct BuildItem3mf {
    object_id: String,
    transform: DAffine3,
}

struct Parsed3mfModel {
    objects: HashMap<String, Object3mf>,
    object_order: Vec<String>,
    build_items: Vec<BuildItem3mf>,
}

fn load_3mf_model(
    archive: &mut ZipArchive<Cursor<Vec<u8>>>,
    model_path: &str,
    extra_scale: f64,
    exec: &ExecutionContext,
    label: &str,
) -> Result<Parsed3mfModel> {
    let xml = read_zip_entry_string(archive, model_path, MAX_3MF_XML_BYTES, label)?;
    parse_3mf_model_xml(&xml, extra_scale, exec, label)
}

fn parse_3mf_unit_scale(unit: Option<&str>, label: &str) -> Result<f64> {
    match unit.map(str::to_ascii_lowercase).as_deref() {
        None | Some("millimeter") => Ok(1.0),
        Some("micron") => Ok(0.001),
        Some("centimeter") => Ok(10.0),
        Some("inch") => Ok(25.4),
        Some("foot") => Ok(304.8),
        Some("meter") => Ok(1000.0),
        Some(other) => bail!("{label}: unsupported 3MF unit {other:?}"),
    }
}

/// Parses a 3MF 3×4 affine transform (`m00 m01 m02 m10 m11 m12 m20 m21 m22 m30 m31 m32`),
/// applying `unit_scale` to the translation components.
fn parse_3mf_transform(raw: &str, unit_scale: f64, label: &str) -> Result<DAffine3> {
    let values: Vec<f64> = raw
        .split_ascii_whitespace()
        .map(|s| {
            s.parse::<f64>()
                .map_err(|_| anyhow!("{label}: invalid number {s:?} in 3MF transform"))
        })
        .collect::<Result<_>>()?;
    ensure!(
        values.len() == 12,
        "{label}: 3MF transform must have 12 numbers, got {}",
        values.len()
    );
    for &v in &values {
        ensure!(
            v.is_finite(),
            "{label}: 3MF transform contains non-finite value {v}"
        );
    }
    let affine = DAffine3::from_cols(
        DVec3::new(values[0], values[1], values[2]),
        DVec3::new(values[3], values[4], values[5]),
        DVec3::new(values[6], values[7], values[8]),
        DVec3::new(
            values[9] * unit_scale,
            values[10] * unit_scale,
            values[11] * unit_scale,
        ),
    );
    ensure!(
        affine.matrix3.determinant().abs() > 1e-12,
        "{label}: 3MF transform is singular (zero determinant)"
    );
    Ok(affine)
}

fn attr<'a>(attrs: &'a [(String, String)], key: &str) -> Option<&'a str> {
    attrs
        .iter()
        .find(|(k, _)| k.eq_ignore_ascii_case(key))
        .map(|(_, v)| v.as_str())
}

fn parse_3mf_model_xml(
    xml: &str,
    extra_scale: f64,
    exec: &ExecutionContext,
    label: &str,
) -> Result<Parsed3mfModel> {
    let mut unit_scale = extra_scale;
    let mut objects: HashMap<String, Object3mf> = HashMap::new();
    let mut object_order: Vec<String> = Vec::new();
    let mut build_items: Vec<BuildItem3mf> = Vec::new();

    let mut current_obj_id: Option<String> = None;
    let mut current_obj: Option<Object3mf> = None;
    let mut current_mesh: Option<Raw3mfMesh> = None;
    let mut in_build = false;
    let mut tag_count: usize = 0;

    for tag in XmlTagIter::new(xml) {
        tag_count += 1;
        if tag_count.is_multiple_of(8192) && exec.is_cancelled() {
            bail!("the script ran out of time");
        }
        match tag {
            XmlTag::Start {
                name,
                attrs,
                self_closing,
            } => {
                if name.eq_ignore_ascii_case("model") {
                    unit_scale = parse_3mf_unit_scale(attr(&attrs, "unit"), label)? * extra_scale;
                } else if name.eq_ignore_ascii_case("object") {
                    let id = attr(&attrs, "id")
                        .ok_or_else(|| anyhow!("{label}: <object> missing `id` attribute"))?
                        .to_string();
                    let obj = Object3mf {
                        name: attr(&attrs, "name").map(str::to_string),
                        object_type: attr(&attrs, "type").map(str::to_string),
                        mesh: None,
                        components: Vec::new(),
                    };
                    if self_closing {
                        if !objects.contains_key(&id) {
                            object_order.push(id.clone());
                        }
                        objects.insert(id, obj);
                    } else {
                        current_obj_id = Some(id);
                        current_obj = Some(obj);
                    }
                } else if name.eq_ignore_ascii_case("mesh") && current_obj.is_some() {
                    if !self_closing {
                        current_mesh = Some(Raw3mfMesh {
                            vertices: Vec::new(),
                            triangles: Vec::new(),
                        });
                    }
                } else if name.eq_ignore_ascii_case("vertex") {
                    if let Some(mesh) = current_mesh.as_mut() {
                        let parse_coord = |k: &str| -> Result<f64> {
                            let s = attr(&attrs, k).ok_or_else(|| {
                                anyhow!("{label}: <vertex> missing `{k}` attribute")
                            })?;
                            let v = s.parse::<f64>().map_err(|_| {
                                anyhow!("{label}: invalid <vertex {k}={s:?}> coordinate")
                            })?;
                            ensure!(v.is_finite(), "{label}: non-finite <vertex {k}={s:?}>");
                            Ok(v * unit_scale)
                        };
                        mesh.vertices.push([
                            parse_coord("x")?,
                            parse_coord("y")?,
                            parse_coord("z")?,
                        ]);
                    }
                } else if name.eq_ignore_ascii_case("triangle") {
                    if let Some(mesh) = current_mesh.as_mut() {
                        let parse_idx = |k: &str| -> Result<usize> {
                            let s = attr(&attrs, k).ok_or_else(|| {
                                anyhow!("{label}: <triangle> missing `{k}` attribute")
                            })?;
                            s.parse::<usize>().map_err(|_| {
                                anyhow!("{label}: invalid <triangle {k}={s:?}> index")
                            })
                        };
                        ensure!(
                            mesh.triangles.len() < geom::MAX_TRIANGLES,
                            "{label}: 3MF mesh exceeds the {} triangle limit",
                            geom::MAX_TRIANGLES
                        );
                        mesh.triangles.push([
                            parse_idx("v1")?,
                            parse_idx("v2")?,
                            parse_idx("v3")?,
                        ]);
                    }
                } else if name.eq_ignore_ascii_case("component") {
                    if let Some(obj) = current_obj.as_mut() {
                        let object_id = attr(&attrs, "objectid")
                            .ok_or_else(|| {
                                anyhow!("{label}: <component> missing `objectid` attribute")
                            })?
                            .to_string();
                        let path = attr(&attrs, "path").map(str::to_string);
                        let transform = match attr(&attrs, "transform") {
                            Some(t) => parse_3mf_transform(t, unit_scale, label)?,
                            None => DAffine3::IDENTITY,
                        };
                        obj.components.push(Component3mf {
                            object_id,
                            path,
                            transform,
                        });
                    }
                } else if name.eq_ignore_ascii_case("build") && !self_closing {
                    in_build = true;
                } else if name.eq_ignore_ascii_case("item") && in_build {
                    let object_id = attr(&attrs, "objectid")
                        .ok_or_else(|| anyhow!("{label}: <item> missing `objectid` attribute"))?
                        .to_string();
                    let transform = match attr(&attrs, "transform") {
                        Some(t) => parse_3mf_transform(t, unit_scale, label)?,
                        None => DAffine3::IDENTITY,
                    };
                    build_items.push(BuildItem3mf {
                        object_id,
                        transform,
                    });
                }
            }
            XmlTag::End { name } => {
                if name.eq_ignore_ascii_case("mesh") {
                    if let (Some(obj), Some(mesh)) = (current_obj.as_mut(), current_mesh.take()) {
                        obj.mesh = Some(mesh);
                    }
                } else if name.eq_ignore_ascii_case("object") {
                    if let (Some(id), Some(obj)) = (current_obj_id.take(), current_obj.take()) {
                        if !objects.contains_key(&id) {
                            object_order.push(id.clone());
                        }
                        objects.insert(id, obj);
                    }
                    current_mesh = None;
                } else if name.eq_ignore_ascii_case("build") {
                    in_build = false;
                }
            }
        }
    }

    Ok(Parsed3mfModel {
        objects,
        object_order,
        build_items,
    })
}

// ── Minimal XML tag scanner for 3MF & OPC `.rels` ───────────────────

enum XmlTag {
    Start {
        name: String,
        attrs: Vec<(String, String)>,
        self_closing: bool,
    },
    End {
        name: String,
    },
}

struct XmlTagIter<'a> {
    bytes: &'a [u8],
    pos: usize,
}

impl<'a> XmlTagIter<'a> {
    fn new(xml: &'a str) -> Self {
        Self {
            bytes: xml.as_bytes(),
            pos: 0,
        }
    }

    fn skip_ws(&mut self) {
        while self.pos < self.bytes.len() && self.bytes[self.pos].is_ascii_whitespace() {
            self.pos += 1;
        }
    }

    fn starts_with(&self, needle: &[u8]) -> bool {
        self.bytes[self.pos..].starts_with(needle)
    }

    fn skip_until(&mut self, needle: &[u8]) {
        if let Some(rel) = self.bytes[self.pos..]
            .windows(needle.len())
            .position(|w| w == needle)
        {
            self.pos += rel + needle.len();
        } else {
            self.pos = self.bytes.len();
        }
    }

    fn read_name(&mut self) -> &'a str {
        let start = self.pos;
        while self.pos < self.bytes.len() {
            let b = self.bytes[self.pos];
            if b.is_ascii_whitespace() || matches!(b, b'/' | b'>' | b'=' | b'<' | b'"' | b'\'') {
                break;
            }
            self.pos += 1;
        }
        std::str::from_utf8(&self.bytes[start..self.pos]).unwrap_or("")
    }

    fn read_quoted(&mut self) -> Option<String> {
        let quote = *self.bytes.get(self.pos)?;
        if quote != b'"' && quote != b'\'' {
            return None;
        }
        self.pos += 1;
        let start = self.pos;
        while self.pos < self.bytes.len() && self.bytes[self.pos] != quote {
            self.pos += 1;
        }
        let raw = std::str::from_utf8(&self.bytes[start..self.pos]).unwrap_or("");
        if self.pos < self.bytes.len() {
            self.pos += 1;
        }
        Some(unescape_xml(raw))
    }
}

impl Iterator for XmlTagIter<'_> {
    type Item = XmlTag;

    fn next(&mut self) -> Option<Self::Item> {
        loop {
            while self.pos < self.bytes.len() && self.bytes[self.pos] != b'<' {
                self.pos += 1;
            }
            if self.pos >= self.bytes.len() {
                return None;
            }
            if self.starts_with(b"<!--") {
                self.pos += 4;
                self.skip_until(b"-->");
                continue;
            }
            if self.starts_with(b"<![CDATA[") {
                self.pos += 9;
                self.skip_until(b"]]>");
                continue;
            }
            if self.starts_with(b"<?") {
                self.pos += 2;
                self.skip_until(b"?>");
                continue;
            }
            if self.starts_with(b"<!") {
                self.pos += 2;
                self.skip_until(b">");
                continue;
            }

            // Advance past `<`.
            self.pos += 1;
            self.skip_ws();
            if self.bytes.get(self.pos) == Some(&b'/') {
                self.pos += 1;
                self.skip_ws();
                let full_name = self.read_name();
                let name = strip_ns_prefix(full_name).to_string();
                self.skip_until(b">");
                return Some(XmlTag::End { name });
            }

            let full_name = self.read_name();
            if full_name.is_empty() {
                self.skip_until(b">");
                continue;
            }
            let name = strip_ns_prefix(full_name).to_string();
            let mut attrs = Vec::new();
            let mut self_closing = false;

            loop {
                self.skip_ws();
                let Some(&b) = self.bytes.get(self.pos) else {
                    break;
                };
                if b == b'>' {
                    self.pos += 1;
                    break;
                }
                if b == b'/' {
                    self.pos += 1;
                    if self.bytes.get(self.pos) == Some(&b'>') {
                        self.pos += 1;
                    }
                    self_closing = true;
                    break;
                }
                let attr_key = self.read_name();
                if attr_key.is_empty() {
                    self.pos += 1;
                    continue;
                }
                self.skip_ws();
                if self.bytes.get(self.pos) == Some(&b'=') {
                    self.pos += 1;
                    self.skip_ws();
                    if let Some(val) = self.read_quoted() {
                        attrs.push((strip_ns_prefix(attr_key).to_string(), val));
                    }
                }
            }

            return Some(XmlTag::Start {
                name,
                attrs,
                self_closing,
            });
        }
    }
}

fn strip_ns_prefix(name: &str) -> &str {
    name.rsplit_once(':').map_or(name, |(_, local)| local)
}

fn unescape_xml(s: &str) -> String {
    if !s.contains('&') {
        return s.to_string();
    }
    let mut out = String::with_capacity(s.len());
    let mut rest = s;
    while let Some(amp) = rest.find('&') {
        out.push_str(&rest[..amp]);
        let after = &rest[amp + 1..];
        if let Some(semi) = after.find(';') {
            let entity = &after[..semi];
            match entity {
                "amp" => out.push('&'),
                "lt" => out.push('<'),
                "gt" => out.push('>'),
                "quot" => out.push('"'),
                "apos" => out.push('\''),
                _ if entity.starts_with("#x") || entity.starts_with("#X") => {
                    if let Some(ch) = u32::from_str_radix(&entity[2..], 16)
                        .ok()
                        .and_then(char::from_u32)
                    {
                        out.push(ch);
                    }
                }
                _ if entity.starts_with('#') => {
                    if let Some(ch) = entity[1..].parse::<u32>().ok().and_then(char::from_u32) {
                        out.push(ch);
                    }
                }
                _ => {
                    out.push('&');
                    out.push_str(entity);
                    out.push(';');
                }
            }
            rest = &after[semi + 1..];
        } else {
            out.push('&');
            rest = after;
        }
    }
    out.push_str(rest);
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn unit_cube_ascii_stl() -> &'static str {
        r#"solid cube
  facet normal 0 0 -1
    outer loop
      vertex 0 0 0
      vertex 0 10 0
      vertex 10 10 0
    endloop
  endfacet
  facet normal 0 0 -1
    outer loop
      vertex 0 0 0
      vertex 10 10 0
      vertex 10 0 0
    endloop
  endfacet
  facet normal 0 0 1
    outer loop
      vertex 0 0 10
      vertex 10 10 10
      vertex 0 10 10
    endloop
  endfacet
  facet normal 0 0 1
    outer loop
      vertex 0 0 10
      vertex 10 0 10
      vertex 10 10 10
    endloop
  endfacet
  facet normal 0 -1 0
    outer loop
      vertex 0 0 0
      vertex 10 0 0
      vertex 10 0 10
    endloop
  endfacet
  facet normal 0 -1 0
    outer loop
      vertex 0 0 0
      vertex 10 0 10
      vertex 0 0 10
    endloop
  endfacet
  facet normal 0 1 0
    outer loop
      vertex 0 10 0
      vertex 10 10 10
      vertex 10 10 0
    endloop
  endfacet
  facet normal 0 1 0
    outer loop
      vertex 0 10 0
      vertex 0 10 10
      vertex 10 10 10
    endloop
  endfacet
  facet normal -1 0 0
    outer loop
      vertex 0 0 0
      vertex 0 0 10
      vertex 0 10 10
    endloop
  endfacet
  facet normal -1 0 0
    outer loop
      vertex 0 0 0
      vertex 0 10 10
      vertex 0 10 0
    endloop
  endfacet
  facet normal 1 0 0
    outer loop
      vertex 10 0 0
      vertex 10 10 10
      vertex 10 0 10
    endloop
  endfacet
  facet normal 1 0 0
    outer loop
      vertex 10 0 0
      vertex 10 10 0
      vertex 10 10 10
    endloop
  endfacet
endsolid cube
"#
    }

    #[test]
    fn ascii_stl_parses_and_welds_into_watertight_manifold() {
        let exec = ExecutionContext::new();
        let m = parse_stl(
            unit_cube_ascii_stl().as_bytes(),
            &ImportOptions::default(),
            &exec,
            "cube.stl",
        )
        .unwrap();
        assert!((m.volume() - 1000.0).abs() < 1e-4, "vol={}", m.volume());
    }

    #[test]
    fn binary_stl_with_solid_header_is_parsed_as_binary() {
        let mut buf = Vec::new();
        let mut header = [0u8; 80];
        header[..6].copy_from_slice(b"solid ");
        buf.extend_from_slice(&header);
        // Tetrahedron (4 triangles)
        buf.extend_from_slice(&4u32.to_le_bytes());
        let tris: [[[f32; 3]; 3]; 4] = [
            [[0.0, 0.0, 0.0], [0.0, 10.0, 0.0], [10.0, 0.0, 0.0]],
            [[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [0.0, 0.0, 10.0]],
            [[0.0, 0.0, 0.0], [0.0, 0.0, 10.0], [0.0, 10.0, 0.0]],
            [[10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 10.0]],
        ];
        for tri in tris {
            buf.extend_from_slice(&[0u8; 12]);
            for v in tri {
                for f in v {
                    buf.extend_from_slice(&f.to_le_bytes());
                }
            }
            buf.extend_from_slice(&0u16.to_le_bytes());
        }
        let exec = ExecutionContext::new();
        let m = parse_stl(&buf, &ImportOptions::default(), &exec, "tet.stl").unwrap();
        let expected_vol = 1000.0 / 6.0;
        assert!(
            (m.volume() - expected_vol).abs() < 1e-3,
            "vol={}",
            m.volume()
        );
    }

    #[test]
    fn open_stl_is_rejected_with_actionable_error() {
        // Remove the last facet from the cube so it has an open boundary.
        let open = unit_cube_ascii_stl().replace(
            "  facet normal 1 0 0\n    outer loop\n      vertex 10 0 0\n      vertex 10 10 0\n      vertex 10 10 10\n    endloop\n  endfacet\n",
            "",
        );
        let exec = ExecutionContext::new();
        let err = parse_stl(
            open.as_bytes(),
            &ImportOptions::default(),
            &exec,
            "open.stl",
        )
        .unwrap_err()
        .to_string();
        assert!(err.contains("watertight manifold"), "{err}");
    }

    #[test]
    fn stl_scale_and_weld_quantization_guard_work() {
        let exec = ExecutionContext::new();
        let scaled = parse_stl(
            unit_cube_ascii_stl().as_bytes(),
            &ImportOptions {
                scale: 2.0,
                weld_tol_mm: 1e-3,
            },
            &exec,
            "scaled.stl",
        )
        .unwrap();
        assert!(
            (scaled.volume() - 8000.0).abs() < 1e-2,
            "vol={}",
            scaled.volume()
        );

        // Huge scale at fine weld tolerance trips the dynamic i64 overflow guard cleanly.
        let huge = parse_stl(
            unit_cube_ascii_stl().as_bytes(),
            &ImportOptions {
                scale: 1e12,
                weld_tol_mm: 1e-7,
            },
            &exec,
            "huge.stl",
        )
        .unwrap_err()
        .to_string();
        assert!(huge.contains("exceeds"), "{huge}");
    }

    #[test]
    fn parse_3mf_transform_applies_row_vector_convention_and_unit_scale() {
        // Translation (2, 3, 4) in cm -> (20, 30, 40) mm, with 90° Z rotation.
        let xform = parse_3mf_transform("0 1 0 -1 0 0 0 0 1 2 3 4", 10.0, "test").unwrap();
        let p = xform.transform_point3(DVec3::new(1.0, 0.0, 0.0));
        assert!((p - DVec3::new(20.0, 31.0, 40.0)).length() < 1e-9, "{p}");
    }
}
