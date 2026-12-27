//! Accumulates how far each part tilts, moves and turns.

use crate::convert::{SCALE, pose_from_meters};
use crate::topology::Link;
use anvil_core::{JointKind, PartMotionSummary};
use rapier3d::math::{Pose as RPose, Rotation, Vector};

/// Net turn (deg) below which a rotation has no meaningful axis.
const NO_TURN_DEG: f32 = 1e-4;

pub(super) struct MotionTracker {
    start_pose: RPose,
    /// Center of mass in the part's frame (m).
    local_com: Vector,
    /// Center of mass in world space at the start (m).
    start_com: Vector,
    /// Orientation up to which `turned_rad` has been accumulated.
    counted: Rotation,
    current: Rotation,
    turned_rad: f32,
    max_tilt_deg: f32,
    max_displacement_m: f32,
    min_com_z_m: f32,
    max_com_z_m: f32,
}

impl MotionTracker {
    pub fn new(start: &RPose, local_com: Vector) -> Self {
        let start_com = start.transform_point(local_com);
        Self {
            start_pose: *start,
            local_com,
            start_com,
            counted: start.rotation,
            current: start.rotation,
            turned_rad: 0.0,
            max_tilt_deg: 0.0,
            max_displacement_m: 0.0,
            min_com_z_m: start_com.z,
            max_com_z_m: start_com.z,
        }
    }

    pub fn update(&mut self, pose: &RPose) {
        /// Smallest turn added to the total, which keeps contact jitter out of it.
        const TURN_RESOLUTION_RAD: f32 = 0.002;
        let com = pose.transform_point(self.local_com);
        self.max_displacement_m = self.max_displacement_m.max((com - self.start_com).length());
        self.min_com_z_m = self.min_com_z_m.min(com.z);
        self.max_com_z_m = self.max_com_z_m.max(com.z);

        let up = pose.rotation * (self.start_pose.rotation.inverse() * Vector::Z);
        let tilt = up.x.hypot(up.y).atan2(up.z).to_degrees();
        self.max_tilt_deg = self.max_tilt_deg.max(tilt);

        self.current = pose.rotation;
        let turn = angle_between(self.counted, self.current);
        if turn > TURN_RESOLUTION_RAD {
            self.turned_rad += turn;
            self.counted = self.current;
        }
    }

    /// Everything the part did up to `final_pose` (m), where it moves at the given world-space
    /// velocities.
    pub fn summarize(
        &self,
        name: &str,
        final_pose: &RPose,
        linvel_m_s: Vector,
        angvel_rad_s: Vector,
    ) -> PartMotionSummary {
        const MM: f32 = 1.0 / SCALE;
        let to_start = self.start_pose.rotation.inverse();
        let final_com = final_pose.transform_point(self.local_com);
        let delta = final_com - self.start_com;
        let turn_world = (final_pose.rotation * to_start).normalize();
        let turn_local = (to_start * final_pose.rotation).normalize();
        let (axis_world, net_rotation_deg) = shortest_arc(turn_world);
        let (axis_local, _) = shortest_arc(turn_local);
        PartMotionSummary {
            name: name.into(),
            start_pose: pose_from_meters(&self.start_pose),
            final_pose: pose_from_meters(final_pose),
            start_com_mm: scaled(self.start_com, MM),
            final_com_mm: scaled(final_com, MM),
            delta_position_world_mm: scaled(delta, MM),
            delta_position_local_mm: scaled(to_start * delta, MM),
            max_displacement_mm: self.max_displacement_m * MM,
            delta_rotation_world_deg: euler_deg(turn_world),
            delta_rotation_local_deg: euler_deg(turn_local),
            net_rotation_axis_world: scaled(axis_world, 1.0),
            net_rotation_axis_local: scaled(axis_local, 1.0),
            net_rotation_deg,
            total_rotation_deg: self.total_rotation_deg(),
            max_tilt_deg: self.max_tilt_deg,
            min_com_z_mm: self.min_com_z_m * MM,
            max_com_z_mm: self.max_com_z_m * MM,
            final_linvel_mm_s: scaled(linvel_m_s, MM),
            final_angvel_deg_s: scaled(angvel_rad_s, 1.0_f32.to_degrees()),
        }
    }

    fn total_rotation_deg(&self) -> f32 {
        let total = self.turned_rad + angle_between(self.counted, self.current);
        total.to_degrees()
    }
}

/// A finite vector in another unit. The result is finite too, since JSON cannot hold an infinity,
/// and has no negative zeros.
fn scaled(v: Vector, factor: f32) -> [f32; 3] {
    (v * factor)
        .to_array()
        .map(|c| c.clamp(f32::MIN, f32::MAX) + 0.0)
}

/// Extrinsic XYZ Euler angles (deg), the convention of [`anvil_core::Pose::from_pos_euler_deg`].
fn euler_deg(q: Rotation) -> [f32; 3] {
    let q = glam::Quat::from_array(q.to_array());
    let (x, y, z) = q.to_euler(glam::EulerRot::XYZEx);
    [x, y, z].map(|angle| angle.to_degrees() + 0.0)
}

/// Unit axis of the shortest turn that `q` describes, and its angle about that axis (deg, 0 to
/// 180). The axis is zero when there is next to no turn.
fn shortest_arc(q: Rotation) -> (Vector, f32) {
    let q = if q.w < 0.0 { -q } else { q };
    let angle_deg = (2.0 * q.xyz().length().atan2(q.w)).to_degrees();
    let axis = if angle_deg < NO_TURN_DEG {
        Vector::ZERO
    } else {
        q.xyz().normalize()
    };
    (axis, angle_deg)
}

/// Follows a motorized joint: its child as seen from its parent.
pub(super) struct MotorTracker {
    /// Index into the joints of the assembly.
    pub joint: usize,
    parent: Option<usize>,
    child: usize,
    angular: bool,
    start: RPose,
    /// Farthest that the joint got from where it started (rad or m). Turns count up to 180°.
    pub farthest: f32,
}

impl MotorTracker {
    pub fn new(link: &Link, pose_of: impl Fn(usize) -> RPose) -> Self {
        let mut tracker = Self {
            joint: link.joint,
            parent: link.parent,
            child: link.child,
            angular: link.kind == JointKind::Revolute,
            start: RPose::IDENTITY,
            farthest: 0.0,
        };
        tracker.start = tracker.relative(pose_of);
        tracker
    }

    pub fn update(&mut self, poses: &[RPose]) {
        let current = self.relative(|part| poses[part]);
        let distance = if self.angular {
            angle_between(self.start.rotation, current.rotation)
        } else {
            (current.translation - self.start.translation).length()
        };
        self.farthest = self.farthest.max(distance);
    }

    fn relative(&self, pose_of: impl Fn(usize) -> RPose) -> RPose {
        let child = pose_of(self.child);
        self.parent
            .map_or(child, |parent| pose_of(parent).inv_mul(&child))
    }
}

pub(super) fn angle_between(a: Rotation, b: Rotation) -> f32 {
    let d = b * a.inverse();
    2.0 * d.xyz().length().atan2(d.w.abs())
}
