//! Motorized joints, gears and racks, solved in the joint space of the mechanism.
//!
//! Every motor and coupling is a linear relation between joint rates: `rate = target` for a motor,
//! `rate(driven) - ratio * rate(driver) = 0` for a gear pair, for which Rapier has no constraint.
//! The relations are solved together, using the reduced mass matrix of the mechanism. A motor
//! therefore feels the weight and reflected inertia of everything it moves, however far off-center
//! (Rapier's own joint motors converge poorly there), and every impulse has its reaction. Angles
//! are measured relative to the body that carries the axis, so planetary stages work as well.
//!
//! A mechanism on a base that can move, such as a crane on a loose foot, sees less inertia than one
//! bolted to the world, because the base recoils. The mass matrix accounts for that, so the relative
//! rates come out as intended however light the base is.
//!
//! A joint that reaches one of its limits holds back everything coupled to it, down to the motor.
//!
//! Contact forces only become known while Rapier solves a step. Rapier's joint motors hold the
//! planned rates against them, with whatever strength the train's motors have left. There are two
//! ways to deal with loads that last:
//!
//! - Those of the previous step are taken into account up front, which lets a light coupled part
//!   carry a heavy payload.
//! - They are left to Rapier altogether. That suits parts that drive each other by contact, whose
//!   load jumps from tooth to tooth: a load that is expected but does not come would fling the
//!   part ahead of its motor. Every bit of overlap that Rapier pushes out moves a light pinion back
//!   a little, which the motors make up for in the next step.

mod build;
mod rows;

use self::build::Builder;
use self::rows::{Row, Side, Solution, Stop, jacobian, regularized_inverse, solve};
use crate::colliders::BodyMass;
use crate::convert::{SCALE, dvec, from_dvec};
use crate::topology::Topology;
use anvil_core::{Assembly, JointDef, JointKind};
use anyhow::Result;
use glam::{DMat3, DQuat, DVec3};
use rapier3d::dynamics::{ImpulseJointHandle, JointAxis, RigidBodyHandle, RigidBodySet};
use rapier3d::math::{Pose as RPose, Rotation};
use rapier3d::na::{DMatrix, DVector};
use rapier3d::pipeline::PhysicsWorld;
use std::collections::BTreeMap;
use std::f64::consts::{PI, TAU};

/// Motor strength used when a joint does not specify `motor_max_force`.
const DEFAULT_MOTOR_TORQUE_NM: f32 = 5.0;
const DEFAULT_MOTOR_FORCE_N: f32 = 200.0;
/// Damping of Rapier's joint motors, stiff enough to hold a rate under loads far heavier than the
/// moving part.
pub(crate) const MOTOR_DAMPING: f32 = 1.0e8;

/// A velocity motor in SI units: rad/s and N·m for hinges, m/s and N for sliders.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Motor {
    pub velocity: f64,
    pub max_force: f64,
}

impl Motor {
    pub fn of(def: &JointDef) -> Option<Self> {
        let velocity = def.motor_velocity? as f64;
        let (scale, default_force) = match def.kind {
            JointKind::Revolute => (1.0, DEFAULT_MOTOR_TORQUE_NM),
            JointKind::Prismatic => (SCALE as f64, DEFAULT_MOTOR_FORCE_N),
            _ => return None,
        };
        Some(Self {
            velocity: velocity * scale,
            max_force: def.motor_max_force.unwrap_or(default_force).abs() as f64,
        })
    }
}

/// Force (N) and torque about the center of mass (N·m) that contacts exert on a part.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Load {
    pub force: DVec3,
    pub torque: DVec3,
}

impl Load {
    /// The part of a load that two consecutive steps have in common. A lasting load passes
    /// unchanged, while the spike of an impact is left out.
    pub fn lasting(previous: &Self, current: &Self) -> Self {
        let common = |a: DVec3, b: DVec3| {
            let smaller = a.abs().min(b.abs()) * b.signum();
            DVec3::select(
                a.cmpeq(DVec3::ZERO) | (a * b).cmple(DVec3::ZERO),
                DVec3::ZERO,
                smaller,
            )
        };
        Self {
            force: common(previous.force, current.force),
            torque: common(previous.torque, current.torque),
        }
    }
}

/// Joint limits in SI units, ordered.
pub(crate) fn limits_si(def: &JointDef) -> Option<[f64; 2]> {
    let [a, b] = def.limits?;
    let scale = match def.kind {
        JointKind::Prismatic => SCALE as f64,
        _ => 1.0,
    };
    Some([a.min(b) as f64 * scale, a.max(b) as f64 * scale])
}

/// One hinge or slider coordinate: motion of `near` relative to `far` along the joint axis.
#[derive(Clone)]
struct Dof {
    link: usize,
    angular: bool,
    near: usize,
    /// Body carrying the axis; `None` for the world.
    far: Option<usize>,
    /// Whether `near` is the child of the joint, so that the coordinate grows with the joint's.
    along_joint: bool,
    /// Axis and anchor in the frame of `far`.
    axis: DVec3,
    anchor: DVec3,
    /// Pose of `near` in the frame of `far` at the initial configuration.
    rest_position: DVec3,
    rest_rotation: DQuat,
    motor: Option<Motor>,
    limits: Option<[f64; 2]>,
    /// Coordinate relative to the initial configuration (unwrapped radians, or meters).
    value: f64,
    /// Value that the last step was meant to end at.
    planned: f64,
}

impl Dof {
    /// How far the last step fell short of its plan. A motor that was overpowered does not catch up
    /// on all it lost.
    fn shortfall(&self) -> f64 {
        const MAX_ANGLE_RAD: f64 = 0.01;
        const MAX_DISTANCE_M: f64 = 1.0e-4;
        let limit = if self.angular {
            MAX_ANGLE_RAD
        } else {
            MAX_DISTANCE_M
        };
        (self.planned - self.value).clamp(-limit, limit)
    }
}

/// A body moved by the train and the coordinates it moves with, root first.
#[derive(Clone)]
struct Member {
    body: usize,
    chain: Vec<usize>,
    /// Index of the base that carries the chain; `None` when that is part of the world.
    base: Option<usize>,
}

/// A rigid group that carries members of the train and is free to move itself.
#[derive(Clone)]
struct Base {
    parts: Vec<usize>,
}

/// A joint that closes a loop, such as the last hinge of a four-bar linkage. It has no coordinate
/// of its own but restricts the others.
#[derive(Clone)]
struct Closure {
    kind: JointKind,
    parent: Option<usize>,
    child: usize,
    /// Anchor and axis in the frame of `child`.
    anchor: DVec3,
    axis: DVec3,
}

#[derive(Clone)]
pub(crate) struct Drivetrain {
    dofs: Vec<Dof>,
    members: Vec<Member>,
    bases: Vec<Base>,
    couplings: Vec<Vec<(usize, f64)>>,
    closures: Vec<Closure>,
    masses: Vec<BodyMass>,
    holds: Vec<Hold>,
}

/// A coordinate whose rate follows from the rates of the motors alone.
#[derive(Clone)]
struct Hold {
    dof: usize,
    /// Motorized coordinates and the rate they contribute to `dof` per unit of their own.
    drivers: Vec<(usize, f64)>,
}

struct BodyState {
    position: DVec3,
    rotation: DQuat,
    com: DVec3,
    linear: DVec3,
    angular: DVec3,
}

/// World-space axis and anchor of a coordinate.
#[derive(Clone, Copy)]
struct Screw {
    angular: bool,
    axis: DVec3,
    anchor: DVec3,
}

/// Motions of a body, as an index and the linear and angular velocity at its center of mass.
type Twists = Vec<(usize, (DVec3, DVec3))>;

impl Screw {
    /// The six independent motions of a free body: along and about the axes through `origin`.
    fn freedoms(origin: DVec3) -> [Self; 6] {
        std::array::from_fn(|i| Self {
            angular: i >= 3,
            axis: DVec3::AXES[i % 3],
            anchor: origin,
        })
    }

    /// Linear and angular velocity given to a body with the center of mass at `com` by a unit rate.
    fn twist(&self, com: DVec3) -> (DVec3, DVec3) {
        if self.angular {
            (self.axis.cross(com - self.anchor), self.axis)
        } else {
            (self.axis, DVec3::ZERO)
        }
    }
}

/// Instantaneous kinematics and mass matrix of the train.
struct Snapshot {
    states: Vec<Option<BodyState>>,
    screws: Vec<Screw>,
    /// The mechanism on every base.
    wholes: Vec<Whole>,
    mass_inverse: DMatrix<f64>,
    rates: DVector<f64>,
}

/// A base together with everything it carries, seen as one floating body. Forces between its parts
/// leave the momentum of the whole as it is, which determines how the base moves.
struct Whole {
    /// Point that the momentum and the motion of the base refer to.
    origin: DVec3,
    /// Inverse of the inertia against motions of the base that keep every coordinate fixed. Such
    /// motions and momenta have a linear part in their first three rows and an angular one below.
    inertia_inverse: DMatrix<f64>,
    /// Momentum per unit rate of every coordinate while the base stands still.
    carried: DMatrix<f64>,
    momentum: DVector<f64>,
}

impl Whole {
    /// Velocity and spin that a base motion gives to a body with the center of mass at `com`.
    fn at(&self, com: DVec3, motion: &DVector<f64>) -> (DVec3, DVec3) {
        let linear = DVec3::new(motion[0], motion[1], motion[2]);
        let spin = DVec3::new(motion[3], motion[4], motion[5]);
        (linear + spin.cross(com - self.origin), spin)
    }

    /// Motion of the base when the coordinates move at `rates`.
    fn base_motion(&self, rates: &DVector<f64>) -> DVector<f64> {
        &self.inertia_inverse * (&self.momentum - &self.carried * rates)
    }

    /// Change of the motion of the base when the rates change by the given amounts.
    fn recoil(&self, change: &DVector<f64>) -> DVector<f64> {
        -(&self.inertia_inverse * (&self.carried * change))
    }
}

impl Drivetrain {
    /// Builds the solver for the motorized joints of the assembly and, if `coupled`, its gears and
    /// racks; `None` when there is nothing to drive.
    pub fn new(
        assembly: &Assembly,
        topology: &Topology,
        masses: &[BodyMass],
        poses: &[RPose],
        coupled: bool,
    ) -> Result<Option<Self>> {
        let mut builder = Builder::new(assembly, topology, poses);
        let mut couplings = Vec::new();
        for (index, link) in topology.links.iter().enumerate() {
            let def = &assembly.joints[link.joint];
            if link.is_coupling() {
                if coupled {
                    couplings.push(builder.coupling(link)?);
                }
            } else if Motor::of(def).is_some() && !builder.add_joint(index) {
                tracing::debug!(joint = %def.name, "motor closes a loop and is left to Rapier");
            }
        }
        builder.add_connected();
        if builder.dofs.is_empty() {
            return Ok(None);
        }
        couplings.retain(|row| !row.is_empty());
        let (members, bases) = builder.members();
        Ok(Some(Self {
            members,
            bases,
            closures: builder.closures(),
            holds: motor_holds(&builder.dofs, &couplings),
            dofs: builder.dofs,
            couplings,
            masses: masses.to_vec(),
        }))
    }

    /// Whether the motor of this joint is driven by the train instead of by Rapier.
    pub fn drives(&self, link: usize) -> bool {
        self.dofs.iter().any(|d| d.link == link)
    }

    /// Adds the forces that keep the train together and its motors on target during the coming
    /// step. Call after every other external force of the step has been added. `links` holds the
    /// Rapier joint of every link of the topology and `loads` the expected contact load of every
    /// part, or `None` to leave contacts to Rapier.
    pub fn drive(
        &mut self,
        world: &mut PhysicsWorld,
        handles: &[RigidBodyHandle],
        links: &[Option<ImpulseJointHandle>],
        loads: Option<&[Load]>,
        dt: f64,
    ) {
        let bodies = &mut world.bodies;
        let snapshot = self.snapshot(bodies, handles);
        let external: Vec<Impulse> = self
            .members
            .iter()
            .map(|member| {
                let body = &bodies[handles[member.body]];
                let load = loads.map_or_else(Load::default, |loads| loads[member.body]);
                let weight = dvec(world.gravity) * self.masses[member.body].mass;
                Impulse {
                    linear: (dvec(body.user_force()) + weight + load.force) * dt,
                    angular: (dvec(body.user_torque()) + load.torque) * dt,
                }
            })
            .collect();
        let mut push = DVector::zeros(self.dofs.len());
        for (member, external) in self.members.iter().zip(&external) {
            let com = snapshot.state(member.body).com;
            for &d in &member.chain {
                let (linear, angular) = snapshot.screws[d].twist(com);
                push[d] += linear.dot(external.linear) + angular.dot(external.angular);
            }
        }
        let free = &snapshot.rates + &snapshot.mass_inverse * push;
        // Rates at which a coordinate gets to its limits during this step, and no farther.
        let reachable = |value: f64, [low, high]: [f64; 2]| {
            [
                ((low - value) / dt).min(0.0),
                ((high - value) / dt).max(0.0),
            ]
        };

        let mut rows = self.coupling_rows();
        rows.extend(self.closure_rows(&snapshot));
        rows.extend(self.pinned_rows(bodies, handles));
        let first_motor = rows.len();
        let mut spare_force = vec![0.0; self.dofs.len()];
        for (d, dof) in self.dofs.iter().enumerate() {
            if let Some(motor) = dof.motor {
                let mut target = motor.velocity;
                if loads.is_none() {
                    target += dof.shortfall() / dt;
                }
                if let Some(limits) = dof.limits {
                    let [low, high] = reachable(dof.value, limits);
                    target = target.min(high).max(low);
                }
                rows.push(Row {
                    coefficients: vec![(d, 1.0)],
                    rhs: target,
                    max_impulse: motor.max_force * dt,
                });
            }
        }
        let stops = self.stops(reachable);
        let mut solution = solve(&snapshot.mass_inverse, &free, &rows, &stops);
        if !stops.is_empty() {
            // A motor whose load rests against a stop only needs the force that keeps it there. The
            // rest is left to hold it against loads that are not known yet.
            for row in &mut rows[first_motor..] {
                let (motorized, _) = row.coefficients[0];
                row.rhs = free[motorized] + solution.change[motorized];
            }
            solution = solve(&snapshot.mass_inverse, &free, &rows, &stops);
        }
        let Solution { change, impulses } = solution;
        let planned = free + change;
        let base_motions: Vec<DVector<f64>> = snapshot
            .wholes
            .iter()
            .map(|whole| whole.base_motion(&planned))
            .collect();
        // The joints supply whatever the external forces lack to give every body its planned motion.
        let joint_impulses = self
            .members
            .iter()
            .zip(&external)
            .map(|(member, external)| {
                let state = snapshot.state(member.body);
                let (mut linear, mut angular) = self.carried_velocity(&snapshot, member, &planned);
                if let Some(base) = member.base {
                    let (v, w) = snapshot.wholes[base].at(state.com, &base_motions[base]);
                    linear += v;
                    angular += w;
                }
                let needed = self.momentum(
                    &snapshot,
                    member,
                    linear - state.linear,
                    angular - state.angular,
                );
                Impulse {
                    linear: needed.linear - external.linear,
                    angular: needed.angular - external.angular,
                }
            });
        for (body, impulse) in self.with_reactions(&snapshot, joint_impulses) {
            let body = &mut bodies[handles[body]];
            body.add_force(from_dvec(impulse.linear / dt), true);
            body.add_torque(from_dvec(impulse.angular / dt), true);
        }

        for (row, impulse) in rows.iter().zip(&impulses).skip(first_motor) {
            let (motorized, _) = row.coefficients[0];
            spare_force[motorized] = ((row.max_impulse - impulse.abs()) / dt).max(0.0);
        }
        for hold in &self.holds {
            let dof = &self.dofs[hold.dof];
            let Some(joint) =
                links[dof.link].and_then(|handle| world.impulse_joints.get_mut(handle, true))
            else {
                continue;
            };
            let (axis, direction) = (
                if dof.angular {
                    JointAxis::AngX
                } else {
                    JointAxis::LinX
                },
                if dof.along_joint { 1.0 } else { -1.0 },
            );
            let strength = hold
                .drivers
                .iter()
                .map(|&(motorized, rate)| spare_force[motorized] / rate.abs())
                .fold(f64::INFINITY, f64::min);
            joint
                .data
                .set_motor_velocity(axis, (planned[hold.dof] * direction) as f32, MOTOR_DAMPING)
                .set_motor_max_force(axis, strength as f32);
        }
        for (dof, rate) in self.dofs.iter_mut().zip(planned.iter()) {
            dof.planned = dof.value + rate * dt;
        }
    }

    /// Removes the coupling error left by the step, in velocity and in phase, without moving any
    /// joint past its limits.
    pub fn correct(&mut self, bodies: &mut RigidBodySet, handles: &[RigidBodyHandle]) {
        /// Distance from a limit (rad, m) that is rounding rather than free travel.
        const AT_LIMIT: f64 = 1.0e-6;

        self.measure(bodies, handles);
        if self.couplings.is_empty() {
            return;
        }
        let snapshot = self.snapshot(bodies, handles);
        let mut rows = self.coupling_rows();
        let first_closure = rows.len();
        rows.extend(self.closure_rows(&snapshot));
        rows.extend(self.pinned_rows(bodies, handles));
        // A coordinate at a limit may only move away from it.
        let stops = self.stops(|value, [low, high]| {
            [
                if value <= low + AT_LIMIT {
                    0.0
                } else {
                    f64::NEG_INFINITY
                },
                if value >= high - AT_LIMIT {
                    0.0
                } else {
                    f64::INFINITY
                },
            ]
        });
        let change = solve(&snapshot.mass_inverse, &snapshot.rates, &rows, &stops).change;
        let mut accelerate = |body: usize, linear: DVec3, angular: DVec3| {
            let state = snapshot.state(body);
            let body = &mut bodies[handles[body]];
            if !body.is_dynamic() {
                return;
            }
            body.set_linvel(from_dvec(state.linear + linear), true);
            body.set_angvel(from_dvec(state.angular + angular), true);
        };
        for member in &self.members {
            let com = snapshot.state(member.body).com;
            let (linear, angular) = self.carried_velocity(&snapshot, member, &change);
            let (v, w) = member.base.map_or_else(Default::default, |base| {
                let whole = &snapshot.wholes[base];
                whole.at(com, &whole.recoil(&change))
            });
            accelerate(member.body, linear + v, angular + w);
        }
        for (base, whole) in self.bases.iter().zip(&snapshot.wholes) {
            let recoil = whole.recoil(&change);
            for &part in &base.parts {
                let (linear, angular) = whole.at(snapshot.state(part).com, &recoil);
                accelerate(part, linear, angular);
            }
        }

        let values = DVector::from_iterator(self.dofs.len(), self.dofs.iter().map(|d| d.value));
        // Loops are already closed by Rapier and only have to stay that way.
        for row in &mut rows[first_closure..] {
            row.rhs = row.coefficients.iter().map(|&(d, c)| c * values[d]).sum();
        }
        // A coordinate that is already past a limit is left for the joint to pull back.
        let stops = self.stops(|value, [low, high]| [low.min(value), high.max(value)]);
        let shift = solve(&snapshot.mass_inverse, &values, &rows, &stops).change;
        for (dof, delta) in self.dofs.iter_mut().zip(shift.iter()) {
            dof.value += delta;
        }
        for member in &self.members {
            let state = snapshot.state(member.body);
            let (mut position, mut rotation) = (state.position, state.rotation);
            let mut moved = false;
            // The screws describe the axes before any shift. Starting at the leaf turns every
            // joint about its axis before the joints below it carry both along.
            for &d in member.chain.iter().rev() {
                let screw = snapshot.screws[d];
                if shift[d].abs() < 1e-9 {
                    continue;
                }
                moved = true;
                if screw.angular {
                    let turn = DQuat::from_axis_angle(screw.axis, shift[d]);
                    position = screw.anchor + turn * (position - screw.anchor);
                    rotation = turn * rotation;
                } else {
                    position += screw.axis * shift[d];
                }
            }
            if moved && bodies[handles[member.body]].is_dynamic() {
                bodies[handles[member.body]].set_position(rapier_pose(position, rotation), true);
            }
        }
    }

    /// Zero-rate constraints for coordinates whose moved body is currently pinned in space.
    fn pinned_rows(&self, bodies: &RigidBodySet, handles: &[RigidBodyHandle]) -> Vec<Row> {
        self.dofs
            .iter()
            .enumerate()
            .filter(|(_, dof)| !bodies[handles[dof.near]].is_dynamic())
            .map(|(d, _)| Row {
                coefficients: vec![(d, 1.0)],
                rhs: 0.0,
                max_impulse: f64::INFINITY,
            })
            .collect()
    }

    /// Stops of every limited coordinate. `bounds` turns its value and limits into the lowest and
    /// highest value allowed for the quantity being solved.
    fn stops(&self, bounds: impl Fn(f64, [f64; 2]) -> [f64; 2]) -> Vec<Stop> {
        self.dofs
            .iter()
            .enumerate()
            .filter_map(|(d, dof)| Some((d, bounds(dof.value, dof.limits?))))
            .flat_map(|(coordinate, [low, high])| {
                [(Side::Low, low), (Side::High, high)].map(|(side, bound)| Stop {
                    coordinate,
                    side,
                    bound,
                })
            })
            .collect()
    }

    fn coupling_rows(&self) -> Vec<Row> {
        self.couplings
            .iter()
            .map(|coefficients| Row {
                coefficients: coefficients.clone(),
                rhs: 0.0,
                max_impulse: f64::INFINITY,
            })
            .collect()
    }

    /// Relations that keep the two sides of every loop-closing joint moving together.
    fn closure_rows(&self, snapshot: &Snapshot) -> Vec<Row> {
        /// Rates below these cannot be told from rounding: the direction is already restricted
        /// by the rest of the mechanism, like the one out of the plane of a planar linkage.
        const MIN_LEVER_M: f64 = 1.0e-6;
        const MIN_ALIGNMENT: f64 = 1.0e-4;

        let mut rows = Vec::new();
        for closure in &self.closures {
            let child = snapshot.state(closure.child);
            let point = child.position + child.rotation * closure.anchor;
            let axis = child.rotation * closure.axis;
            let across = [
                axis.any_orthonormal_vector(),
                axis.cross(axis.any_orthonormal_vector()),
            ];
            let all = [DVec3::X, DVec3::Y, DVec3::Z];
            let (linear, angular): (&[DVec3], &[DVec3]) = match closure.kind {
                JointKind::Spherical => (&all, &[]),
                JointKind::Prismatic => (&across, &all),
                _ => (&all, &across),
            };
            let sides = [(Some(closure.child), 1.0), (closure.parent, -1.0)];
            let mut restrict = |direction: DVec3, spin: bool, threshold: f64| {
                let mut row: BTreeMap<usize, f64> = BTreeMap::new();
                for (body, sign) in sides {
                    let member = self.members.iter().find(|m| Some(m.body) == body);
                    for &d in member.map_or(&[][..], |m| &m.chain) {
                        let (velocity, rotation) = snapshot.screws[d].twist(point);
                        let motion = if spin { rotation } else { velocity };
                        *row.entry(d).or_default() += sign * motion.dot(direction);
                    }
                }
                if row.values().any(|c| c.abs() > threshold) {
                    rows.push(Row {
                        coefficients: row.into_iter().collect(),
                        rhs: 0.0,
                        max_impulse: f64::INFINITY,
                    });
                }
            };
            for &direction in linear {
                restrict(direction, false, MIN_LEVER_M);
            }
            for &direction in angular {
                restrict(direction, true, MIN_ALIGNMENT);
            }
        }
        rows
    }

    fn snapshot(&self, bodies: &RigidBodySet, handles: &[RigidBodyHandle]) -> Snapshot {
        let mut states: Vec<Option<BodyState>> = (0..handles.len()).map(|_| None).collect();
        let involved = self
            .members
            .iter()
            .map(|m| m.body)
            .chain(self.dofs.iter().filter_map(|d| d.far))
            .chain(self.bases.iter().flat_map(|b| b.parts.iter().copied()));
        for body in involved {
            states[body]
                .get_or_insert_with(|| body_state(bodies, handles[body], self.masses[body].com));
        }
        let state = |body: usize| states[body].as_ref().expect("body belongs to the train");

        let screws: Vec<Screw> = self
            .dofs
            .iter()
            .map(|dof| match dof.far {
                Some(far) => {
                    let far = state(far);
                    Screw {
                        angular: dof.angular,
                        axis: far.rotation * dof.axis,
                        anchor: far.position + far.rotation * dof.anchor,
                    }
                }
                None => Screw {
                    angular: dof.angular,
                    axis: dof.axis,
                    anchor: dof.anchor,
                },
            })
            .collect();

        let count = self.dofs.len();
        let rates = DVector::from_iterator(
            count,
            self.dofs.iter().zip(&screws).map(|(dof, screw)| {
                let near = state(dof.near);
                let (linear, angular) = match dof.far.map(state) {
                    Some(far) => (
                        near.linear - far.linear - far.angular.cross(near.com - far.com),
                        near.angular - far.angular,
                    ),
                    None => (near.linear, near.angular),
                };
                screw.axis.dot(if dof.angular { angular } else { linear })
            }),
        );

        // Adds the inertia of a body between every motion of `rows` and every motion of `columns`.
        let add_inertia =
            |matrix: &mut DMatrix<f64>, body: usize, rows: &Twists, columns: &Twists| {
                let props = &self.masses[body];
                let inertia = world_tensor(&props.inertia, state(body).rotation);
                for &(i, (vi, wi)) in rows {
                    for &(j, (vj, wj)) in columns {
                        matrix[(i, j)] += props.mass * vi.dot(vj) + wi.dot(inertia * wj);
                    }
                }
            };
        let carried: Vec<Twists> = self
            .members
            .iter()
            .map(|member| {
                let com = state(member.body).com;
                let chain = member.chain.iter();
                chain.map(|&d| (d, screws[d].twist(com))).collect()
            })
            .collect();
        let mut mass = DMatrix::zeros(count, count);
        for (member, twists) in self.members.iter().zip(&carried) {
            add_inertia(&mut mass, member.body, twists, twists);
        }
        let wholes: Vec<Whole> = self
            .bases
            .iter()
            .enumerate()
            .map(|(index, base)| {
                let origin = state(base.parts[0]).com;
                let freedoms = Screw::freedoms(origin);
                let mut inertia = DMatrix::zeros(6, 6);
                let mut coupling = DMatrix::zeros(6, count);
                let mut momentum = DMatrix::zeros(6, 1);
                let still = Vec::new();
                let standing = base.parts.iter().map(|&part| (part, &still));
                let moving = self.members.iter().zip(&carried);
                let moving = moving.filter(|(member, _)| member.base == Some(index));
                for (body, twists) in standing.chain(moving.map(|(m, twists)| (m.body, twists))) {
                    let BodyState {
                        com,
                        linear,
                        angular,
                        ..
                    } = *state(body);
                    let motions: Twists = freedoms
                        .iter()
                        .map(|screw| screw.twist(com))
                        .enumerate()
                        .collect();
                    add_inertia(&mut inertia, body, &motions, &motions);
                    add_inertia(&mut coupling, body, &motions, twists);
                    let motion = vec![(0, (linear, angular))];
                    add_inertia(&mut momentum, body, &motions, &motion);
                }
                Whole {
                    origin,
                    inertia_inverse: regularized_inverse(&inertia),
                    carried: coupling,
                    momentum: momentum.column(0).into_owned(),
                }
            })
            .collect();
        for whole in &wholes {
            mass -= whole.carried.transpose() * &whole.inertia_inverse * &whole.carried;
        }
        Snapshot {
            states,
            screws,
            wholes,
            mass_inverse: regularized_inverse(&mass),
            rates,
        }
    }

    /// Body that carries the whole chain of a member; `None` for the world.
    fn carrier(&self, member: &Member) -> Option<usize> {
        member.chain.first().and_then(|&d| self.dofs[d].far)
    }

    /// Velocity of a member's center of mass and its spin, relative to the base, when the
    /// coordinates move at `rates`.
    fn carried_velocity(
        &self,
        snapshot: &Snapshot,
        member: &Member,
        rates: &DVector<f64>,
    ) -> (DVec3, DVec3) {
        let com = snapshot.state(member.body).com;
        member
            .chain
            .iter()
            .fold((DVec3::ZERO, DVec3::ZERO), |(linear, angular), &d| {
                let (v, w) = snapshot.screws[d].twist(com);
                (linear + v * rates[d], angular + w * rates[d])
            })
    }

    /// Impulse that changes the velocity of a member by the given amounts.
    fn momentum(
        &self,
        snapshot: &Snapshot,
        member: &Member,
        linear: DVec3,
        angular: DVec3,
    ) -> Impulse {
        let props = &self.masses[member.body];
        let rotation = snapshot.state(member.body).rotation;
        Impulse {
            linear: linear * props.mass,
            angular: world_tensor(&props.inertia, rotation) * angular,
        }
    }

    /// Adds up the impulse of every member and the opposite one on the base it stands on, if that
    /// can move.
    fn with_reactions(
        &self,
        snapshot: &Snapshot,
        impulses: impl Iterator<Item = Impulse>,
    ) -> BTreeMap<usize, Impulse> {
        let mut totals: BTreeMap<usize, Impulse> = BTreeMap::new();
        for (member, impulse) in self.members.iter().zip(impulses) {
            let total = totals.entry(member.body).or_default();
            total.linear += impulse.linear;
            total.angular += impulse.angular;
            if let Some(base) = self.carrier(member).filter(|_| member.base.is_some()) {
                let arm = snapshot.state(member.body).com - snapshot.state(base).com;
                let reaction = totals.entry(base).or_default();
                reaction.linear -= impulse.linear;
                reaction.angular -= impulse.angular + arm.cross(impulse.linear);
            }
        }
        totals
    }

    /// Updates every coordinate from the current body poses.
    fn measure(&mut self, bodies: &RigidBodySet, handles: &[RigidBodyHandle]) {
        for dof in &mut self.dofs {
            let near = body_state(bodies, handles[dof.near], DVec3::ZERO);
            let (position, rotation) = match dof.far {
                Some(far) => {
                    let far = body_state(bodies, handles[far], DVec3::ZERO);
                    let inverse = far.rotation.inverse();
                    (
                        inverse * (near.position - far.position),
                        inverse * near.rotation,
                    )
                }
                None => (near.position, near.rotation),
            };
            dof.value = if dof.angular {
                let turn = rotation * dof.rest_rotation.inverse();
                let angle = 2.0 * turn.xyz().dot(dof.axis).atan2(turn.w);
                dof.value + wrap_angle(angle - dof.value)
            } else {
                (position - dof.rest_position).dot(dof.axis)
            };
        }
    }
}

impl Snapshot {
    fn state(&self, body: usize) -> &BodyState {
        self.states[body]
            .as_ref()
            .expect("body belongs to the train")
    }
}

/// Linear impulse and angular impulse about the center of mass.
#[derive(Clone, Copy, Default)]
struct Impulse {
    linear: DVec3,
    angular: DVec3,
}

/// Finds the coordinates that cannot move on their own once every motor runs at a given rate.
fn motor_holds(dofs: &[Dof], couplings: &[Vec<(usize, f64)>]) -> Vec<Hold> {
    let motorized: Vec<usize> = (0..dofs.len())
        .filter(|&d| dofs[d].motor.is_some())
        .collect();
    let motor_rows: Vec<Vec<(usize, f64)>> = motorized.iter().map(|&d| vec![(d, 1.0)]).collect();
    let rows: Vec<&[(usize, f64)]> = couplings
        .iter()
        .chain(&motor_rows)
        .map(|row| &row[..])
        .collect();
    let relations = jacobian(rows.into_iter(), dofs.len());
    // Column `d` combines the relations into the best match for "the rate of `d`".
    let combine = regularized_inverse(&(&relations * relations.transpose())) * &relations;
    let reached = relations.transpose() * &combine;
    (0..dofs.len())
        .filter(|&d| (reached[(d, d)] - 1.0).abs() < 1e-4)
        .map(|d| Hold {
            dof: d,
            drivers: motorized
                .iter()
                .enumerate()
                .map(|(m, &motor)| (motor, combine[(couplings.len() + m, d)]))
                .filter(|(_, rate)| rate.abs() > 1e-9)
                .collect(),
        })
        .collect()
}

fn world_tensor(local: &DMat3, rotation: DQuat) -> DMat3 {
    let r = DMat3::from_quat(rotation);
    r * *local * r.transpose()
}

fn body_state(bodies: &RigidBodySet, handle: RigidBodyHandle, local_com: DVec3) -> BodyState {
    let body = &bodies[handle];
    let (position, rotation) = split_pose(body.position());
    BodyState {
        position,
        rotation,
        com: position + rotation * local_com,
        linear: dvec(body.linvel()),
        angular: dvec(body.angvel()),
    }
}

fn split_pose(pose: &RPose) -> (DVec3, DQuat) {
    let q = pose.rotation;
    let rotation = DQuat::from_xyzw(q.x as f64, q.y as f64, q.z as f64, q.w as f64).normalize();
    (dvec(pose.translation), rotation)
}

fn rapier_pose(position: DVec3, rotation: DQuat) -> RPose {
    let q = rotation.normalize();
    RPose::from_parts(
        from_dvec(position),
        Rotation::from_xyzw(q.x as f32, q.y as f32, q.z as f32, q.w as f32),
    )
}

/// Maps an angle to (-π, π].
fn wrap_angle(angle: f64) -> f64 {
    let wrapped = angle.rem_euclid(TAU);
    if wrapped > PI { wrapped - TAU } else { wrapped }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_the_lasting_part_of_a_load_is_expected() {
        let load = |force: [f64; 3]| Load {
            force: DVec3::from_array(force),
            torque: DVec3::ZERO,
        };
        let lasting = Load::lasting(&load([2.0, -1.0, 5.0]), &load([3.0, 4.0, 0.0]));
        assert_eq!(lasting.force, DVec3::new(2.0, 0.0, 0.0));
        let lasting = Load::lasting(&load([-3.0, 0.0, -1.0]), &load([-2.0, 4.0, -1.0]));
        assert_eq!(lasting.force, DVec3::new(-2.0, 0.0, -1.0));
    }
}
