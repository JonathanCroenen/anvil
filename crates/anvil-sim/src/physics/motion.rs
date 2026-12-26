//! Accumulates how far each part tilts, moves and turns.

use rapier3d::math::{Pose as RPose, Rotation, Vector};

/// Share of its height above the floor that a part's center of mass may lose after a push before
/// it counts as fallen.
const FALL_FRACTION: f32 = 0.3;

pub(super) struct MotionTracker {
    local_com: Vector,
    start_com: Vector,
    start_rotation: Rotation,
    /// Orientation up to which `turned_rad` has been accumulated.
    counted: Rotation,
    current: Rotation,
    turned_rad: f32,
    pub max_tilt_deg: f32,
    pub max_displacement_m: f32,
    /// Height of the center of mass when the first push started.
    height_when_pushed: Option<f32>,
    pub fell: bool,
}

impl MotionTracker {
    pub fn new(start: &RPose, local_com: Vector) -> Self {
        Self {
            local_com,
            start_com: start.transform_point(local_com),
            start_rotation: start.rotation,
            counted: start.rotation,
            current: start.rotation,
            turned_rad: 0.0,
            max_tilt_deg: 0.0,
            max_displacement_m: 0.0,
            height_when_pushed: None,
            fell: false,
        }
    }

    pub fn update(&mut self, pose: &RPose, floor: Option<f32>, pushed: bool) {
        /// Smallest turn added to the total, which keeps contact jitter out of it.
        const TURN_RESOLUTION_RAD: f32 = 0.002;
        let com = pose.transform_point(self.local_com);
        self.max_displacement_m = self.max_displacement_m.max((com - self.start_com).length());

        let up = pose.rotation * (self.start_rotation.inverse() * Vector::Z);
        let tilt = up.x.hypot(up.y).atan2(up.z).to_degrees();
        self.max_tilt_deg = self.max_tilt_deg.max(tilt);

        self.current = pose.rotation;
        let turn = angle_between(self.counted, self.current);
        if turn > TURN_RESOLUTION_RAD {
            self.turned_rad += turn;
            self.counted = self.current;
        }

        if pushed && let Some(floor) = floor {
            let height = com.z - floor;
            let reference = *self.height_when_pushed.get_or_insert(height);
            self.fell |= reference > 0.0 && height < (1.0 - FALL_FRACTION) * reference;
        }
    }

    pub fn total_rotation_deg(&self) -> f32 {
        let total = self.turned_rad + angle_between(self.counted, self.current);
        total.to_degrees()
    }
}

pub(super) fn angle_between(a: Rotation, b: Rotation) -> f32 {
    let d = b * a.inverse();
    2.0 * d.xyz().length().atan2(d.w.abs())
}
