//! Cross-sections of a part along one direction, taken from the load to the support.
//!
//! Every plane cuts the part in two or more pieces. The piece that holds the load is only held in
//! place by its cross-section, as long as it does not reach the support: equilibrium of that piece
//! then gives the force and moment in the section. A branch of the part that carries nothing is cut
//! off as a piece of its own and stays free of stress.

use super::section::{Frame, Outline, Section, Stress};
use super::surface::{Region, Surface};
use crate::geometry::DisjointSets;
use glam::{DVec2, DVec3};
use std::collections::BTreeMap;

/// Distance between the planes on either side of a face that is parallel to them.
const STEP_MM: f64 = 1.0e-3;

/// How closely the planes that cut the part follow each other.
#[derive(Clone, Copy, Debug)]
pub(super) struct Slicing {
    /// Evenly spaced planes between the ends of the part and the load.
    pub even_planes: usize,
    /// Vertex heights that get planes of their own, at most, so that short notches are not missed.
    pub vertex_levels: usize,
}

/// The static problem to solve.
pub(super) struct Problem<'a> {
    pub surface: &'a Surface,
    pub force: DVec3,
    pub load: &'a Region,
    pub support: &'a Region,
    /// Whether to treat the part as one piece everywhere, because its load and its support are on
    /// different shells of the mesh.
    pub fused: bool,
    pub slicing: Slicing,
}

/// The stressed cross-sections along one direction.
pub(super) struct Cuts {
    pub frame: Frame,
    /// In ascending order of height; never empty.
    pub sections: Vec<Section>,
    /// Lower height bound of the cut span inside the mesh (support height clamped to mesh min).
    pub lower_bound: f64,
    /// Upper height bound of the cut span inside the mesh (load height clamped to max load grip).
    pub upper_bound: f64,
    /// Fraction of the covered section span whose cross-sections split into `>= 2` solid loops.
    pub multi_member_span_fraction: f64,
    /// Whether each triangle belongs to the piece that holds the load.
    carries: Vec<bool>,
}

impl Cuts {
    /// Cuts the part by planes perpendicular to `normal`, which points towards the load. Returns
    /// `None` when no plane separates the load from the support.
    pub fn new(problem: &Problem, normal: DVec3) -> Option<Self> {
        let surface = problem.surface;
        let frame = Frame::new(surface.center(), normal);
        let mut sweep = Sweep::new(problem, &frame);
        let load_height = frame.height(problem.load.center);
        let grip_height = problem.load.grips.iter().map(|g| frame.height(g.at));
        let upper = load_height.min(grip_height.fold(f64::NEG_INFINITY, f64::max));
        let lower = sweep.heights.iter().copied().fold(f64::INFINITY, f64::min);

        let mut sections = Vec::new();
        let mut lowest = upper;
        let steps = [frame.height(problem.support.center)];
        for height in plane_heights(&sweep.heights, &steps, lower, upper, problem.slicing) {
            let pieces = sweep.advance(height);
            let loaded = sweep.roots(problem.load, height);
            if loaded.is_empty() {
                continue;
            }
            if sweep
                .roots(problem.support, height)
                .iter()
                .any(|root| loaded.contains(root))
            {
                break;
            }
            sweep.settle(&loaded);
            let mut outline = Outline::default();
            for (root, piece) in &pieces {
                if loaded.contains(&sweep.sets.find(*root)) {
                    outline.extend(piece);
                }
            }
            let point = Some(problem.load.center);
            if let Some(section) = Section::new(&frame, height, &outline, problem.force, point) {
                lowest = height;
                sections.push(section);
            }
        }
        // Beam theory does not hold within about a thickness of a point/edge contact, where a
        // cutting plane only shaves a knife-edge sliver off a tilted face or corner.
        let local = 0.25 * (upper - lowest);
        sections.retain(|section| upper - section.height >= section.thickness.min(local));
        if !sections.is_empty() && !has_flat_support(surface, &sweep.heights, lower, &sections) {
            let mut thicknesses: Vec<f64> = sections.iter().map(|s| s.thickness).collect();
            thicknesses.sort_unstable_by(f64::total_cmp);
            let typical = thicknesses[thicknesses.len() / 2];
            let margin = typical.min(local);
            let filtered: Vec<Section> = sections
                .iter()
                .filter(|section| section.height - lower >= margin)
                .cloned()
                .collect();
            if !filtered.is_empty() {
                sections = filtered;
            }
        }
        sections.reverse();
        let support_h = frame.height(problem.support.center);
        let lower_bound = support_h.max(lower);
        let upper_bound = upper;
        let multi_member_span_fraction = multi_member_fraction(&sections);
        let carries = sweep.carries;
        (!sections.is_empty()).then_some(Self {
            frame,
            sections,
            lower_bound,
            upper_bound,
            multi_member_span_fraction,
            carries,
        })
    }

    /// The stress that the force causes by itself, without bending, in the middle of the part.
    pub fn direct(problem: &Problem, normal: DVec3) -> Option<Self> {
        let surface = problem.surface;
        let frame = Frame::new(surface.center(), normal);
        let mut sweep = Sweep::new(problem, &frame);
        let mut outline = Outline::default();
        for piece in sweep.advance(0.0).values() {
            outline.extend(piece);
        }
        let section = Section::new(&frame, 0.0, &outline, problem.force, None)?;
        Some(Self {
            frame,
            sections: vec![section],
            lower_bound: 0.0,
            upper_bound: 0.0,
            multi_member_span_fraction: 0.0,
            carries: vec![true; surface.triangles.len()],
        })
    }

    /// Stress at the center of a triangle of the surface.
    pub fn stress(&self, surface: &Surface, triangle: usize) -> Stress {
        let Some(corners) = surface.triangles[triangle].map(|tri| surface.corners(tri)) else {
            return Stress::default();
        };
        let probe = probe(corners);
        self.stress_at_probe(probe, self.carries[triangle])
    }

    /// Stress at an arbitrary world-space surface point belonging to `triangle`.
    pub fn stress_at(&self, triangle: usize, world_point: DVec3, outward: DVec3) -> Stress {
        let probe = world_point - outward * (2.0 * STEP_MM);
        self.stress_at_probe(probe, self.carries[triangle])
    }

    fn stress_at_probe(&self, probe: DVec3, carries: bool) -> Stress {
        let (height, point) = (self.frame.height(probe), self.frame.in_plane(probe));
        let next = self.sections.partition_point(|s| s.height < height);
        if next == 0 {
            let first = &self.sections[0];
            return first.beyond(point, first.height - height);
        }
        if !carries {
            return Stress::default();
        }
        let below = &self.sections[next - 1];
        let Some(above) = self.sections.get(next) else {
            return below.beyond(point, height - below.height);
        };
        let (down, up) = (height - below.height, above.height - height);
        below
            .near(point, down)
            .lerp(above.near(point, up), down / (down + up))
    }
}

/// Fraction of the span covered by `sections` whose cross-sections split into two or more
/// separate solid loops, weighted by midpoint-Voronoi intervals along height.
fn multi_member_fraction(sections: &[Section]) -> f64 {
    let n = sections.len();
    if n < 2 {
        return 0.0;
    }
    let total_span = sections[n - 1].height - sections[0].height;
    if total_span <= 1.0e-6 {
        return 0.0;
    }
    let mut multi_span = 0.0;
    for i in 0..n {
        if sections[i].positive_loops < 2 {
            continue;
        }
        let left = if i == 0 {
            sections[0].height
        } else {
            0.5 * (sections[i - 1].height + sections[i].height)
        };
        let right = if i + 1 == n {
            sections[n - 1].height
        } else {
            0.5 * (sections[i].height + sections[i + 1].height)
        };
        multi_span += (right - left).max(0.0);
    }
    (multi_span / total_span).clamp(0.0, 1.0)
}

/// Whether the mesh rests on a flat face perpendicular to the cutting normal at `lower`, as
/// opposed to ending in a tilted edge or corner point where thin slices taper to zero area.
fn has_flat_support(
    surface: &Surface,
    heights: &[f64],
    lower: f64,
    sections: &[Section],
) -> bool {
    let band = f64::from(anvil_core::BED_CONTACT_TOLERANCE_MM);
    let mut flat_area = 0.0;
    for tri in surface.triangles.iter().flatten() {
        if tri.iter().all(|&v| heights[v] - lower <= band) {
            let [a, b, c] = surface.corners(*tri);
            flat_area += 0.5 * (b - a).cross(c - a).length();
        }
    }
    let max_area = sections.iter().map(|s| s.area).fold(0.0_f64, f64::max);
    max_area > 0.0 && flat_area >= 0.15 * max_area
}

/// The center of a triangle, moved a little into the material. A face that is parallel to the
/// planes then belongs to the side of it that has material.
fn probe([a, b, c]: [DVec3; 3]) -> DVec3 {
    let outward = (b - a).cross(c - a).normalize_or_zero();
    (a + b + c) / 3.0 - outward * (2.0 * STEP_MM)
}

/// Heights to cut at between two others, from high to low: evenly spaced ones, and one on either
/// side of the vertices and of the given steps.
fn plane_heights(
    vertices: &[f64],
    steps: &[f64],
    lower: f64,
    upper: f64,
    slicing: Slicing,
) -> Vec<f64> {
    let even_planes = slicing.even_planes;
    let range = upper - lower;
    if range <= STEP_MM {
        return Vec::new();
    }
    let step = STEP_MM.min(1.0e-4 * range);
    let gap = (range / slicing.vertex_levels as f64).max(2.5 * step);
    let mut levels: Vec<f64> = vertices.to_vec();
    levels.push(upper);
    levels.sort_unstable_by(f64::total_cmp);
    let mut last = f64::NEG_INFINITY;
    levels.retain(|&level| {
        let apart = level - last >= gap;
        if apart {
            last = level;
        }
        apart
    });
    let mut planes: Vec<f64> = levels
        .iter()
        .chain(steps)
        .flat_map(|level| [level - step, level + step])
        .chain((0..even_planes).map(|i| lower + range * (i as f64 + 0.5) / even_planes as f64))
        .filter(|&h| h > lower && h < upper)
        .collect();
    planes.sort_unstable_by(|a, b| b.total_cmp(a));
    planes.dedup();
    planes
}

/// A plane that moves down through the part and keeps track of the pieces above it.
struct Sweep<'a> {
    surface: &'a Surface,
    frame: &'a Frame,
    /// Height of every vertex.
    heights: Vec<f64>,
    /// Vertices above the plane that are in the same piece. Vertices further down are on their own.
    sets: DisjointSets,
    /// Edges and the height of their lower end, lowest first. Those above the plane are removed.
    edges: Vec<(f64, [usize; 2])>,
    /// Triangles and the height of their highest corner, lowest first. Those that the plane has
    /// reached are removed.
    ahead: Vec<(f64, usize)>,
    /// Triangles that may cross the plane, and the height of their lowest corner.
    crossing: Vec<(f64, usize)>,
    /// Triangles and the height of their center, lowest first, that were not assigned to a piece.
    unsettled: Vec<(f64, usize)>,
    carries: Vec<bool>,
    height: f64,
}

impl<'a> Sweep<'a> {
    fn new(problem: &Problem<'a>, frame: &'a Frame) -> Self {
        let surface = problem.surface;
        let heights: Vec<f64> = surface.vertices.iter().map(|&v| frame.height(v)).collect();
        let triangles = || {
            let indexed = surface.triangles.iter().enumerate();
            indexed.filter_map(|(t, tri)| Some((t, (*tri)?)))
        };
        let mut pairs: Vec<[usize; 2]> = triangles()
            .flat_map(|(_, [a, b, c])| [[a, b], [b, c], [c, a]])
            .map(|[a, b]| [a.min(b), a.max(b)])
            .collect();
        pairs.sort_unstable();
        pairs.dedup();
        let mut edges: Vec<(f64, [usize; 2])> = pairs
            .into_iter()
            .map(|[a, b]| (heights[a].min(heights[b]), [a, b]))
            .collect();
        edges.sort_by(|a, b| a.0.total_cmp(&b.0));
        let sorted = |height: &dyn Fn([usize; 3]) -> f64| {
            let mut list: Vec<(f64, usize)> =
                triangles().map(|(t, tri)| (height(tri), t)).collect();
            list.sort_by(|a, b| a.0.total_cmp(&b.0));
            list
        };
        let mut sets = DisjointSets::new(heights.len());
        if problem.fused {
            for v in 1..heights.len() {
                sets.union(0, v);
            }
        }
        Self {
            ahead: sorted(&|tri| tri.map(|v| heights[v]).into_iter().fold(f64::MIN, f64::max)),
            unsettled: sorted(&|tri| frame.height(probe(surface.corners(tri)))),
            crossing: Vec::new(),
            carries: vec![false; surface.triangles.len()],
            height: f64::INFINITY,
            surface,
            frame,
            heights,
            sets,
            edges,
        }
    }

    /// Moves the plane down to `height`. Returns the outline of the material in it, by the piece
    /// above it.
    fn advance(&mut self, height: f64) -> BTreeMap<usize, Outline> {
        self.height = height;
        while let Some((_, [a, b])) = self.edges.pop_if(|(low, _)| *low > height) {
            self.sets.union(a, b);
        }
        while let Some((_, t)) = self.ahead.pop_if(|(high, _)| *high > height) {
            let Some(tri) = self.surface.triangles[t] else {
                continue;
            };
            let low = tri
                .map(|v| self.heights[v])
                .into_iter()
                .fold(f64::MAX, f64::min);
            self.crossing.push((low, t));
        }
        self.crossing.retain(|(low, _)| *low <= height);

        let mut pieces: BTreeMap<usize, Outline> = BTreeMap::new();
        for i in 0..self.crossing.len() {
            let Some(tri) = self.surface.triangles[self.crossing[i].1] else {
                continue;
            };
            if let Some((above, segment)) = self.intersect(tri) {
                let root = self.sets.find(above);
                pieces.entry(root).or_default().push(segment);
            }
        }
        self.close_cavities(&pieces);
        pieces
    }

    /// The segment in which a triangle crosses the plane, with the material on its left, and a
    /// corner above the plane.
    fn intersect(&self, tri: [usize; 3]) -> Option<(usize, [DVec2; 2])> {
        let mut start = None;
        let mut end = None;
        let mut above = None;
        for [from, to] in [[tri[0], tri[1]], [tri[1], tri[2]], [tri[2], tri[0]]] {
            let is_above = |v: usize| self.heights[v] > self.height;
            let (high, low, crossing) = match (is_above(from), is_above(to)) {
                (true, false) => (from, to, &mut start),
                (false, true) => (to, from, &mut end),
                _ => continue,
            };
            let [p, q] = [low, high].map(|v| self.frame.in_plane(self.surface.vertices[v]));
            let t = (self.height - self.heights[low]) / (self.heights[high] - self.heights[low]);
            *crossing = Some(p + (q - p) * t);
            above = Some(high);
        }
        Some((above?, [start?, end?]))
    }

    /// Joins the wall of every cavity that is open at the plane to the piece around it.
    fn close_cavities(&mut self, pieces: &BTreeMap<usize, Outline>) {
        for (&cavity, wall) in pieces.iter().filter(|(_, outline)| outline.area() < 0.0) {
            let around = pieces
                .iter()
                .filter(|(_, piece)| piece.area() > 0.0 && piece.contains(wall.start()))
                .min_by(|a, b| a.1.area().total_cmp(&b.1.area()));
            if let Some((&piece, _)) = around {
                self.sets.union(piece, cavity);
            }
        }
    }

    /// The pieces above the plane that a region holds on to.
    fn roots(&mut self, region: &Region, height: f64) -> Vec<usize> {
        let mut roots: Vec<usize> = region
            .grips
            .iter()
            .filter(|grip| self.frame.height(grip.at) > height)
            .filter_map(|grip| grip.corners.into_iter().find(|&v| self.heights[v] > height))
            .map(|v| self.sets.find(v))
            .collect();
        roots.sort_unstable();
        roots.dedup();
        roots
    }

    /// Decides for the triangles above the plane whether they are on one of the loaded pieces.
    fn settle(&mut self, loaded: &[usize]) {
        let passed = self
            .unsettled
            .partition_point(|(center, _)| *center <= self.height);
        for (center, t) in self.unsettled.split_off(passed) {
            let corners = self.surface.triangles[t].into_iter().flatten();
            let mut above = corners.filter(|&v| self.heights[v] > self.height);
            match above.next() {
                Some(v) => self.carries[t] = loaded.contains(&self.sets.find(v)),
                None => self.unsettled.push((center, t)),
            }
        }
    }
}
