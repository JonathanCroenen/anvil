//! Maps points between the pose parts are designed in and the pose they are drawn in.
//!
//! Exploded views, live physics and keyframe playback move parts away from their `initial_pose`.
//! Picked points are stored in the designed pose, where they keep their meaning, and are mapped back
//! to wherever the part is shown.

use anvil_core::{Assembly, Pose};
use anvil_render::{PickHit, RenderOptions, part_transforms};
use glam::{Mat4, Vec3};
use std::collections::BTreeMap;

/// Where every part is, relative to the pose it was designed in.
pub struct Placement {
    /// Rigid motion per part that differs from the designed pose; `None` when nothing moved.
    moved: Option<BTreeMap<String, Mat4>>,
}

impl Placement {
    pub fn new(
        assembly: &Assembly,
        poses: Option<&BTreeMap<String, Pose>>,
        explode_factor: f32,
    ) -> Self {
        if poses.is_none() && explode_factor <= 0.0 {
            return Self::designed();
        }
        let moved = assembly
            .parts
            .iter()
            .zip(part_transforms(assembly, poses, explode_factor))
            .map(|(part, transform)| {
                let motion = transform * part.initial_pose.to_mat4().inverse();
                (part.name.clone(), motion)
            })
            .collect();
        Self { moved: Some(moved) }
    }

    /// Every part in the pose it was designed in.
    pub fn designed() -> Self {
        Self { moved: None }
    }

    /// Parts as drawn with `options`.
    pub fn drawn(assembly: &Assembly, options: &RenderOptions) -> Self {
        Self::new(
            assembly,
            options.pose_overrides.as_ref(),
            options.explode_factor,
        )
    }

    fn motion(&self, part: &str) -> Mat4 {
        self.moved
            .as_ref()
            .and_then(|moved| moved.get(part))
            .copied()
            .unwrap_or(Mat4::IDENTITY)
    }

    /// Moves a point on `part` from the designed pose to this placement.
    pub fn place_point(&self, part: &str, designed: Vec3) -> Vec3 {
        self.motion(part).transform_point3(designed)
    }

    /// Rotates a direction on `part` from the designed pose to this placement.
    pub fn place_dir(&self, part: &str, designed: Vec3) -> Vec3 {
        self.motion(part).transform_vector3(designed)
    }

    /// Inverse of [`Self::place_point`].
    pub fn designed_point(&self, part: &str, placed: Vec3) -> Vec3 {
        self.motion(part).inverse().transform_point3(placed)
    }

    /// Inverse of [`Self::place_dir`].
    pub fn designed_dir(&self, part: &str, placed: Vec3) -> Vec3 {
        self.motion(part).inverse().transform_vector3(placed)
    }

    /// The same surface point, with the part in its designed pose.
    pub fn designed_hit(&self, hit: PickHit) -> PickHit {
        if self.moved.is_none() {
            return hit;
        }
        let point = self.designed_point(&hit.part_name, Vec3::from(hit.point_mm));
        let normal = self.designed_dir(&hit.part_name, Vec3::from(hit.normal));
        PickHit {
            point_mm: point.to_array(),
            normal: normal.to_array(),
            ..hit
        }
    }
}
