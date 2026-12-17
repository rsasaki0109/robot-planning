//! Spatial serial manipulator: Denavit-Hartenberg kinematics, recursive
//! Newton-Euler (RNE) inverse dynamics, forward dynamics, joint-space planning
//! among 3D obstacles and a torque-level simulation with several controllers.
//!
//! Links are modelled as solid rods between consecutive joint frames (standard
//! DH), so their mass and inertia need no per-frame bookkeeping. Gravity points
//! along -z. Every joint is revolute.
//!
//! * [`Arm3::rne`] computes the joint torques for given `(q, q̇, q̈)`: a forward
//!   pass propagates angular velocity / acceleration and linear acceleration
//!   from the base to the tool, a backward pass sums forces and moments from the
//!   tool back to the base.
//! * [`Arm3::mass_matrix`] and [`Arm3::forward_dynamics`] are built from RNE
//!   (one call per column, plus one for Coriolis, centrifugal and gravity terms).
//! * [`simulate`] runs a 1 kHz control loop on the forward dynamics with
//!   independent-joint PD, PD + gravity compensation, RNE feed-forward + PD or
//!   computed torque control.

use crate::rng::Rng;
use crate::sampling::StateSpace;
use crate::trajectory::JointTrajectory;

/// 3D vector `[x, y, z]`.
pub type V3 = [f64; 3];
/// 3×3 rotation matrix, row major.
pub type M3 = [[f64; 3]; 3];

/// Gravity acceleration [m/s²].
pub const GRAVITY: V3 = [0.0, 0.0, -9.81];

fn add(a: V3, b: V3) -> V3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn scale(a: V3, k: f64) -> V3 {
    [a[0] * k, a[1] * k, a[2] * k]
}
fn dot(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: V3, b: V3) -> V3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
/// Euclidean norm.
pub fn norm(a: V3) -> f64 {
    dot(a, a).sqrt()
}
fn col(m: &M3, j: usize) -> V3 {
    [m[0][j], m[1][j], m[2][j]]
}
fn mv(m: &M3, v: V3) -> V3 {
    [dot(m[0], v), dot(m[1], v), dot(m[2], v)]
}
fn mm(a: &M3, b: &M3) -> M3 {
    let mut r = [[0.0; 3]; 3];
    for (i, row) in r.iter_mut().enumerate() {
        for (j, v) in row.iter_mut().enumerate() {
            *v = (0..3).map(|k| a[i][k] * b[k][j]).sum();
        }
    }
    r
}
const EYE: M3 = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

/// Solves `a x = b` by Gaussian elimination with partial pivoting.
/// Returns `None` for a singular matrix.
pub fn solve(mut a: Vec<Vec<f64>>, mut b: Vec<f64>) -> Option<Vec<f64>> {
    let n = b.len();
    for c in 0..n {
        let p = (c..n).max_by(|&i, &j| a[i][c].abs().total_cmp(&a[j][c].abs()))?;
        if a[p][c].abs() < 1e-12 {
            return None;
        }
        a.swap(c, p);
        b.swap(c, p);
        for r in c + 1..n {
            let f = a[r][c] / a[c][c];
            if f != 0.0 {
                let pivot = a[c].clone();
                for (x, p) in a[r].iter_mut().zip(&pivot).skip(c) {
                    *x -= f * p;
                }
                b[r] -= f * b[c];
            }
        }
    }
    let mut x = vec![0.0; n];
    for r in (0..n).rev() {
        let s: f64 = (r + 1..n).map(|k| a[r][k] * x[k]).sum();
        x[r] = (b[r] - s) / a[r][r];
    }
    Some(x)
}

/// One revolute joint and the link after it.
#[derive(Debug, Clone, PartialEq)]
pub struct Link3 {
    /// DH link length a [m]
    pub a: f64,
    /// DH twist α [rad]
    pub alpha: f64,
    /// DH offset d [m]
    pub d: f64,
    /// joint angle offset added to q [rad]
    pub offset: f64,
    /// link mass [kg]
    pub mass: f64,
    /// link radius for inertia and collision [m]
    pub radius: f64,
    /// joint limits [rad]
    pub q_min: f64,
    /// joint limits [rad]
    pub q_max: f64,
    /// actuator torque limit [N·m]
    pub tau_max: f64,
    /// reflected rotor inertia [kg·m²]
    pub armature: f64,
    /// viscous friction [N·m·s/rad]
    pub viscous: f64,
}

/// Joint frames of one configuration: `r[i]`, `o[i]` for frame `i` (0 = base).
#[derive(Debug, Clone)]
pub struct Kinematics {
    /// rotation of each frame (world from frame)
    pub r: Vec<M3>,
    /// origin of each frame
    pub o: Vec<V3>,
    /// tool point
    pub tool: V3,
}

/// Spatial serial arm with a point payload at the tool.
#[derive(Debug, Clone, PartialEq)]
pub struct Arm3 {
    /// joints and links from the base
    pub links: Vec<Link3>,
    /// tool length along the last frame's z axis [m]
    pub tool_len: f64,
    /// payload at the tool point [kg]
    pub payload_kg: f64,
}

impl Arm3 {
    /// A 6-axis arm with a spherical wrist: 0.45 m column, 0.45 m upper arm,
    /// 0.42 m forearm, about 1.1 m reach from the shoulder to the tool point.
    /// `q = [0, π/2, 0, 0, 0, 0]` holds the upper arm up and the forearm forward.
    pub fn six_axis() -> Self {
        use std::f64::consts::{FRAC_PI_2, PI};
        let l = |a, alpha, d, mass, radius, lim: (f64, f64), tau_max, armature, viscous| Link3 {
            a,
            alpha,
            d,
            offset: 0.0,
            mass,
            radius,
            q_min: lim.0,
            q_max: lim.1,
            tau_max,
            armature,
            viscous,
        };
        Self {
            links: vec![
                l(0.0, FRAC_PI_2, 0.45, 8.0, 0.09, (-PI, PI), 120.0, 0.3, 2.0),
                l(0.45, 0.0, 0.0, 6.0, 0.06, (-0.3, PI + 0.3), 180.0, 0.3, 2.0),
                l(0.05, FRAC_PI_2, 0.0, 2.5, 0.06, (-2.6, 2.6), 70.0, 0.15, 1.0),
                l(0.0, -FRAC_PI_2, 0.42, 3.0, 0.05, (-PI, PI), 20.0, 0.03, 0.3),
                l(0.0, FRAC_PI_2, 0.0, 1.0, 0.045, (-2.1, 2.1), 20.0, 0.03, 0.3),
                l(0.0, 0.0, 0.08, 0.5, 0.04, (-PI, PI), 8.0, 0.01, 0.1),
            ],
            tool_len: 0.1,
            payload_kg: 1.0,
        }
    }

    /// Number of joints.
    pub fn dof(&self) -> usize {
        self.links.len()
    }

    /// Joint frames and tool point.
    pub fn kinematics(&self, q: &[f64]) -> Kinematics {
        let mut r = vec![EYE];
        let mut o = vec![[0.0; 3]];
        for (l, &qi) in self.links.iter().zip(q) {
            let th = qi + l.offset;
            let (st, ct) = th.sin_cos();
            let (sa, ca) = l.alpha.sin_cos();
            let local = [[ct, -st * ca, st * sa], [st, ct * ca, -ct * sa], [0.0, sa, ca]];
            let prev = *r.last().unwrap();
            o.push(add(*o.last().unwrap(), mv(&prev, [l.a * ct, l.a * st, l.d])));
            r.push(mm(&prev, &local));
        }
        let n = self.dof();
        let tool = add(o[n], scale(col(&r[n], 2), self.tool_len));
        Kinematics { r, o, tool }
    }

    /// Recursive Newton-Euler inverse dynamics: joint torques that produce
    /// accelerations `qdd` at `(q, qd)` under gravity `g` (pass `[0; 3]` for none),
    /// including rotor inertia and viscous friction.
    pub fn rne(&self, q: &[f64], qd: &[f64], qdd: &[f64], g: V3) -> Vec<f64> {
        let n = self.dof();
        let k = self.kinematics(q);
        // forward pass, all vectors in world coordinates
        let (mut w, mut wd) = ([0.0; 3], [0.0; 3]);
        let mut acc = scale(g, -1.0); // acceleration of o[i]; gravity enters as a base acceleration
        let mut force = Vec::with_capacity(n); // net force on each link (incl. payload on the last)
        let mut moment = Vec::with_capacity(n); // net moment about o[i] of each link's inertial forces
        for i in 0..n {
            let z = col(&k.r[i], 2);
            let w_prev = w;
            w = add(w, scale(z, qd[i]));
            wd = add(add(wd, scale(z, qdd[i])), cross(w_prev, scale(z, qd[i])));
            let acc_at = |p: V3| {
                let rp = sub(p, k.o[i]);
                add(acc, add(cross(wd, rp), cross(w, cross(w, rp))))
            };
            let l = &self.links[i];
            let seg = sub(k.o[i + 1], k.o[i]);
            let len = norm(seg);
            let c = add(k.o[i], scale(seg, 0.5));
            let f = scale(acc_at(c), l.mass);
            // rod inertia about its centre: axial m r²/2, transverse m (3r² + L²)/12
            let iw = |v: V3| {
                if len < 1e-9 {
                    return scale(v, 0.4 * l.mass * l.radius * l.radius);
                }
                let u = scale(seg, 1.0 / len);
                let ia = 0.5 * l.mass * l.radius * l.radius;
                let ip = l.mass * (3.0 * l.radius * l.radius + len * len) / 12.0;
                let along = scale(u, dot(u, v));
                add(scale(along, ia), scale(sub(v, along), ip))
            };
            let nn = add(iw(wd), cross(w, iw(w)));
            let mut mom = add(nn, cross(sub(c, k.o[i]), f));
            let mut ftot = f;
            if i == n - 1 && self.payload_kg > 0.0 {
                let fp = scale(acc_at(k.tool), self.payload_kg);
                ftot = add(ftot, fp);
                mom = add(mom, cross(sub(k.tool, k.o[i]), fp));
            }
            force.push(ftot);
            moment.push(mom);
            acc = acc_at(k.o[i + 1]);
        }
        // backward pass: force / moment that link i-1 exerts on link i
        let mut tau = vec![0.0; n];
        let (mut f_next, mut n_next) = ([0.0; 3], [0.0; 3]);
        for i in (0..n).rev() {
            let f_i = add(f_next, force[i]);
            let n_i = add(add(n_next, cross(sub(k.o[i + 1], k.o[i]), f_next)), moment[i]);
            let l = &self.links[i];
            tau[i] = dot(n_i, col(&k.r[i], 2)) + l.armature * qdd[i] + l.viscous * qd[i];
            f_next = f_i;
            n_next = n_i;
        }
        tau
    }

    /// Gravity torques g(q).
    pub fn gravity(&self, q: &[f64]) -> Vec<f64> {
        let z = vec![0.0; self.dof()];
        self.rne(q, &z, &z, GRAVITY)
    }

    /// Joint-space inertia matrix M(q), one RNE call per column.
    pub fn mass_matrix(&self, q: &[f64]) -> Vec<Vec<f64>> {
        let n = self.dof();
        let zero = vec![0.0; n];
        let mut m = vec![vec![0.0; n]; n];
        for j in 0..n {
            let mut e = zero.clone();
            e[j] = 1.0;
            let c = self.rne(q, &zero, &e, [0.0; 3]);
            for i in 0..n {
                m[i][j] = c[i];
            }
        }
        m
    }

    /// Forward dynamics: q̈ = M⁻¹ (τ − C(q, q̇) q̇ − g(q) − friction).
    pub fn forward_dynamics(&self, q: &[f64], qd: &[f64], tau: &[f64]) -> Vec<f64> {
        let n = self.dof();
        let bias = self.rne(q, qd, &vec![0.0; n], GRAVITY);
        let rhs: Vec<f64> = tau.iter().zip(&bias).map(|(t, b)| t - b).collect();
        solve(self.mass_matrix(q), rhs).unwrap_or_else(|| vec![0.0; n])
    }

    /// Kinetic plus potential energy of the links and payload (rotor and
    /// friction excluded), for checks.
    pub fn energy(&self, q: &[f64], qd: &[f64]) -> f64 {
        let n = self.dof();
        let m = self.mass_matrix(q);
        let mut ke = 0.0;
        for i in 0..n {
            for j in 0..n {
                let rotor = if i == j { self.links[i].armature } else { 0.0 };
                ke += 0.5 * qd[i] * (m[i][j] - rotor) * qd[j];
            }
        }
        let k = self.kinematics(q);
        let mut pe = 0.0;
        for i in 0..n {
            pe += self.links[i].mass * 9.81 * 0.5 * (k.o[i][2] + k.o[i + 1][2]);
        }
        ke + pe + self.payload_kg * 9.81 * k.tool[2]
    }

    /// Geometric Jacobian of the tool point: rows 0-2 linear, 3-5 angular.
    pub fn jacobian(&self, q: &[f64]) -> Vec<[f64; 6]> {
        let k = self.kinematics(q);
        (0..self.dof())
            .map(|i| {
                let z = col(&k.r[i], 2);
                let v = cross(z, sub(k.tool, k.o[i]));
                [v[0], v[1], v[2], z[0], z[1], z[2]]
            })
            .collect()
    }

    /// Damped least-squares IK for the tool point, optionally also pointing the
    /// tool axis along `dir`. Returns `None` if it does not converge within limits.
    pub fn ik(&self, target: V3, dir: Option<V3>, q0: &[f64]) -> Option<Vec<f64>> {
        let n = self.dof();
        let mut q = q0.to_vec();
        let rows = if dir.is_some() { 6 } else { 3 };
        for _ in 0..300 {
            let k = self.kinematics(&q);
            let ep = sub(target, k.tool);
            let zt = col(&k.r[n], 2);
            let eo = dir.map_or([0.0; 3], |d| {
                let c = cross(zt, d);
                // pointing the opposite way: cross is ~0, push off the antipode
                if dot(zt, d) < 0.0 && norm(c) < 0.5 {
                    add(c, cross(zt, col(&k.r[n], 0)))
                } else {
                    c
                }
            });
            let ok_o = dir.is_none_or(|d| dot(zt, d) > 0.999);
            if norm(ep) < 1e-4 && ok_o {
                let within = q.iter().zip(&self.links).all(|(v, l)| *v >= l.q_min && *v <= l.q_max);
                return within.then_some(q);
            }
            let e = [ep[0], ep[1], ep[2], eo[0], eo[1], eo[2]];
            let j = self.jacobian(&q);
            // dq = Jᵀ (J Jᵀ + λ² I)⁻¹ e
            let lam2 = 0.01;
            let a: Vec<Vec<f64>> = (0..rows)
                .map(|r| {
                    (0..rows)
                        .map(|c| (0..n).map(|i| j[i][r] * j[i][c]).sum::<f64>() + if r == c { lam2 } else { 0.0 })
                        .collect()
                })
                .collect();
            let y = solve(a, e[..rows].to_vec())?;
            let mut dq: Vec<f64> = (0..n).map(|i| (0..rows).map(|r| j[i][r] * y[r]).sum()).collect();
            let step = dq.iter().map(|v| v * v).sum::<f64>().sqrt();
            if step > 0.3 {
                dq.iter_mut().for_each(|v| *v *= 0.3 / step);
            }
            for (i, v) in q.iter_mut().enumerate() {
                *v = (*v + dq[i]).clamp(self.links[i].q_min, self.links[i].q_max);
            }
        }
        None
    }
}

/// Axis-aligned box or sphere in the workspace.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Obstacle3 {
    /// box between two corners
    Box {
        /// min corner
        min: V3,
        /// max corner
        max: V3,
    },
    /// sphere
    Sphere {
        /// centre
        c: V3,
        /// radius [m]
        r: f64,
    },
}

impl Obstacle3 {
    /// Distance from a point (negative inside).
    pub fn distance(&self, p: V3) -> f64 {
        match *self {
            Obstacle3::Sphere { c, r } => norm(sub(p, c)) - r,
            Obstacle3::Box { min, max } => {
                let d: Vec<f64> = (0..3).map(|i| (min[i] - p[i]).max(p[i] - max[i])).collect();
                let out = [d[0].max(0.0), d[1].max(0.0), d[2].max(0.0)];
                let o = norm(out);
                if o > 0.0 {
                    o
                } else {
                    d[0].max(d[1]).max(d[2])
                }
            }
        }
    }
}

fn point_segment(p: V3, a: V3, b: V3) -> f64 {
    let ab = sub(b, a);
    let l2 = dot(ab, ab);
    let t = if l2 > 0.0 {
        (dot(sub(p, a), ab) / l2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    norm(sub(p, add(a, scale(ab, t))))
}

/// Joint space of an [`Arm3`] among 3D obstacles above a floor at z = 0.
#[derive(Debug, Clone)]
pub struct Arm3Space<'a> {
    /// arm
    pub arm: &'a Arm3,
    /// obstacles
    pub obstacles: &'a [Obstacle3],
    /// required clearance [m]
    pub margin: f64,
}

/// Radius of the gripper / payload around the tool point [m].
pub const GRIPPER_RADIUS: f64 = 0.05;

impl Arm3Space<'_> {
    /// Capsules `(a, b, radius, check floor, check column)` covering the arm.
    fn capsules(&self, k: &Kinematics) -> Vec<(V3, V3, f64, bool, bool)> {
        let n = self.arm.dof();
        let mut c: Vec<_> = (0..n)
            .map(|i| (k.o[i], k.o[i + 1], self.arm.links[i].radius, i > 1, i > 2))
            .collect();
        c.push((k.o[n], k.tool, 0.03, true, true));
        c.push((k.tool, k.tool, GRIPPER_RADIUS, true, true));
        c
    }

    /// Smallest distance between the arm's surface and any obstacle, the floor
    /// or (for the forearm and tool) the base column.
    pub fn clearance(&self, q: &[f64]) -> f64 {
        let k = self.arm.kinematics(q);
        let column = (k.o[0], k.o[1], self.arm.links[0].radius);
        let mut best = f64::INFINITY;
        for (a, b, r, floor, col) in self.capsules(&k) {
            let len = norm(sub(b, a));
            let steps = ((len / 0.03).ceil() as usize).max(1);
            for s in 0..=steps {
                let p = add(a, scale(sub(b, a), s as f64 / steps as f64));
                for o in self.obstacles {
                    best = best.min(o.distance(p) - r);
                }
                if floor {
                    best = best.min(p[2] - r);
                }
                if col {
                    best = best.min(point_segment(p, column.0, column.1) - column.2 - r);
                }
            }
        }
        best
    }
}

impl StateSpace for Arm3Space<'_> {
    type State = Vec<f64>;
    fn sample(&self, rng: &mut Rng) -> Vec<f64> {
        self.arm.links.iter().map(|l| rng.range(l.q_min, l.q_max)).collect()
    }
    fn distance(&self, a: &Vec<f64>, b: &Vec<f64>) -> f64 {
        a.iter().zip(b).map(|(x, y)| (x - y) * (x - y)).sum::<f64>().sqrt()
    }
    fn interpolate(&self, a: &Vec<f64>, b: &Vec<f64>, t: f64) -> Vec<f64> {
        a.iter().zip(b).map(|(x, y)| x + (y - x) * t).collect()
    }
    fn is_valid(&self, q: &Vec<f64>) -> bool {
        q.iter()
            .zip(&self.arm.links)
            .all(|(v, l)| *v >= l.q_min && *v <= l.q_max)
            && self.clearance(q) > self.margin
    }
    fn resolution(&self) -> f64 {
        0.03
    }
}

impl Arm3Space<'_> {
    /// Collision-free IK: tries `n_seeds` random starts and keeps the solution
    /// with the largest clearance.
    pub fn ik_valid(&self, target: V3, dir: Option<V3>, n_seeds: usize, seed: u64) -> Option<Vec<f64>> {
        let mut rng = Rng::new(seed);
        let mut best: Option<(f64, Vec<f64>)> = None;
        for _ in 0..n_seeds {
            let q0 = self.sample(&mut rng);
            if let Some(q) = self.arm.ik(target, dir, &q0) {
                if self.is_valid(&q) {
                    let c = self.clearance(&q);
                    if best.as_ref().is_none_or(|(bc, _)| c > *bc) {
                        best = Some((c, q));
                    }
                }
            }
        }
        best.map(|(_, q)| q)
    }
}

/// Joint-torque controller for [`simulate`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Controller {
    /// τ = Kp e + Kd ė, independent per joint
    Pd,
    /// τ = g(q) + Kp e + Kd ė
    PdGravity,
    /// τ = RNE(q_d, q̇_d, q̈_d) + Kp e + Kd ė (model along the reference)
    FeedForward,
    /// τ = RNE(q, q̇, q̈_d + ωn² e + 2ζωn ė) (exact linearisation by the model)
    ComputedTorque,
}

/// Simulation settings.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SimConfig {
    /// controller
    pub controller: Controller,
    /// control and integration period [s]
    pub dt_s: f64,
    /// closed-loop bandwidth [rad/s]
    pub omega_n: f64,
    /// damping ratio
    pub zeta: f64,
    /// time simulated after the reference has stopped [s]
    pub settle_s: f64,
    /// keep one frame every this many steps
    pub record_every: usize,
}

impl Default for SimConfig {
    fn default() -> Self {
        Self {
            controller: Controller::ComputedTorque,
            dt_s: 0.001,
            omega_n: 15.0,
            zeta: 1.0,
            settle_s: 0.8,
            record_every: 10,
        }
    }
}

/// One recorded instant.
#[derive(Debug, Clone, PartialEq)]
pub struct SimFrame {
    /// time [s]
    pub t_s: f64,
    /// joint angles
    pub q: Vec<f64>,
    /// reference joint angles
    pub q_ref: Vec<f64>,
    /// commanded (saturated) torques
    pub tau: Vec<f64>,
}

/// Simulation output.
#[derive(Debug, Clone, PartialEq)]
pub struct SimResult {
    /// recorded frames
    pub frames: Vec<SimFrame>,
    /// fraction of control steps with at least one saturated joint
    pub saturated_frac: f64,
    /// mechanical work done by the actuators, ∫ Σ |τ q̇| dt [J]
    pub energy_j: f64,
}

/// Simulates `plant` tracking `traj` with a controller that uses `model`
/// (a copy of the plant, possibly with the wrong payload). The plant is
/// integrated with semi-implicit Euler at the control period; torques are
/// clipped to each actuator's limit. PD gains come from the model's inertia at
/// the start: Kp = M_ii ωn², Kd = 2ζ M_ii ωn.
pub fn simulate(plant: &Arm3, model: &Arm3, traj: &JointTrajectory, cfg: &SimConfig) -> SimResult {
    let n = plant.dof();
    let (mut q, _, _) = traj.sample(0.0);
    let mut qd = vec![0.0; n];
    let m0 = model.mass_matrix(&q);
    let kp: Vec<f64> = (0..n).map(|i| m0[i][i] * cfg.omega_n * cfg.omega_n).collect();
    let kd: Vec<f64> = (0..n).map(|i| 2.0 * cfg.zeta * m0[i][i] * cfg.omega_n).collect();
    let t_end = traj.duration_s();
    let steps = ((t_end + cfg.settle_s) / cfg.dt_s).ceil() as usize;
    let mut frames = Vec::with_capacity(steps / cfg.record_every.max(1) + 2);
    let (mut saturated, mut energy) = (0usize, 0.0);
    for step in 0..=steps {
        let t = step as f64 * cfg.dt_s;
        let (qr, qdr, qddr) = traj.sample(t.min(t_end));
        let (qdr, qddr) = if t > t_end {
            (vec![0.0; n], vec![0.0; n])
        } else {
            (qdr, qddr)
        };
        let e: Vec<f64> = (0..n).map(|i| qr[i] - q[i]).collect();
        let ed: Vec<f64> = (0..n).map(|i| qdr[i] - qd[i]).collect();
        let pd: Vec<f64> = (0..n).map(|i| kp[i] * e[i] + kd[i] * ed[i]).collect();
        let mut tau = match cfg.controller {
            Controller::Pd => pd,
            Controller::PdGravity => model.gravity(&q).iter().zip(&pd).map(|(g, p)| g + p).collect(),
            Controller::FeedForward => model
                .rne(&qr, &qdr, &qddr, GRAVITY)
                .iter()
                .zip(&pd)
                .map(|(f, p)| f + p)
                .collect(),
            Controller::ComputedTorque => {
                let (w2, w2z) = (cfg.omega_n * cfg.omega_n, 2.0 * cfg.zeta * cfg.omega_n);
                let v: Vec<f64> = (0..n).map(|i| qddr[i] + w2 * e[i] + w2z * ed[i]).collect();
                model.rne(&q, &qd, &v, GRAVITY)
            }
        };
        let mut sat = false;
        for (i, t) in tau.iter_mut().enumerate() {
            let lim = plant.links[i].tau_max;
            if t.abs() > lim {
                *t = t.clamp(-lim, lim);
                sat = true;
            }
        }
        saturated += sat as usize;
        if step % cfg.record_every.max(1) == 0 || step == steps {
            frames.push(SimFrame {
                t_s: t,
                q: q.clone(),
                q_ref: qr.clone(),
                tau: tau.clone(),
            });
        }
        let qdd = plant.forward_dynamics(&q, &qd, &tau);
        for i in 0..n {
            qd[i] += qdd[i] * cfg.dt_s;
            energy += (tau[i] * qd[i]).abs() * cfg.dt_s;
            q[i] += qd[i] * cfg.dt_s;
        }
    }
    SimResult {
        frames,
        saturated_frac: saturated as f64 / (steps + 1) as f64,
        energy_j: energy,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sampling::{rrt_connect, shortcut, SamplingConfig};

    fn q_test() -> Vec<f64> {
        vec![0.3, 1.1, -0.7, 0.4, 0.9, -0.2]
    }

    #[test]
    fn home_pose_is_an_l() {
        let arm = Arm3::six_axis();
        let k = arm.kinematics(&[0.0, std::f64::consts::FRAC_PI_2, 0.0, 0.0, 0.0, 0.0]);
        // shoulder at 0.45 m, elbow straight above it (+0.05 offset), forearm and tool pointing +x
        assert!(norm(sub(k.o[1], [0.0, 0.0, 0.45])) < 1e-9);
        assert!(norm(sub(k.o[2], [0.0, 0.0, 0.90])) < 1e-9);
        assert!((k.o[4][0] - 0.42).abs() < 1e-9 && (k.o[4][2] - 0.95).abs() < 1e-9);
        assert!(norm(sub(k.tool, [0.6, 0.0, 0.95])) < 1e-9);
    }

    #[test]
    fn gravity_is_the_potential_gradient() {
        let arm = Arm3::six_axis();
        let q = q_test();
        let g = arm.gravity(&q);
        let zero = vec![0.0; 6];
        for i in 0..6 {
            let (mut a, mut b) = (q.clone(), q.clone());
            a[i] += 1e-6;
            b[i] -= 1e-6;
            let dv = (arm.energy(&a, &zero) - arm.energy(&b, &zero)) / 2e-6;
            assert!((dv - g[i]).abs() < 1e-4, "joint {i}: {dv} vs {}", g[i]);
        }
    }

    #[test]
    fn mass_matrix_symmetric_positive() {
        let arm = Arm3::six_axis();
        let m = arm.mass_matrix(&q_test());
        for (i, row) in m.iter().enumerate() {
            assert!(row[i] > 0.0);
            for (j, v) in row.iter().enumerate() {
                assert!((v - m[j][i]).abs() < 1e-9, "M[{i}][{j}]");
            }
        }
        // forward dynamics inverts RNE
        let (q, qd, tau) = (
            q_test(),
            vec![0.5, -0.3, 0.8, 1.0, -0.6, 0.2],
            vec![10.0, 40.0, 5.0, 1.0, 0.5, 0.1],
        );
        let qdd = arm.forward_dynamics(&q, &qd, &tau);
        let back = arm.rne(&q, &qd, &qdd, GRAVITY);
        assert!(back.iter().zip(&tau).all(|(a, b)| (a - b).abs() < 1e-8));
    }

    #[test]
    fn passive_motion_conserves_energy() {
        // no friction, no torque: total energy stays put (checks Coriolis terms)
        let mut arm = Arm3::six_axis();
        arm.links.iter_mut().for_each(|l| {
            l.viscous = 0.0;
            l.armature = 0.0;
        });
        let (mut q, mut qd) = (q_test(), vec![1.0, -0.5, 0.8, 2.0, -1.0, 3.0]);
        let e0 = arm.energy(&q, &qd);
        let dt = 1e-4;
        let mut drift: f64 = 0.0;
        for _ in 0..5000 {
            // RK2 (midpoint)
            let a1 = arm.forward_dynamics(&q, &qd, &[0.0; 6]);
            let qm: Vec<f64> = (0..6).map(|i| q[i] + 0.5 * dt * qd[i]).collect();
            let qdm: Vec<f64> = (0..6).map(|i| qd[i] + 0.5 * dt * a1[i]).collect();
            let a2 = arm.forward_dynamics(&qm, &qdm, &[0.0; 6]);
            for i in 0..6 {
                q[i] += dt * qdm[i];
                qd[i] += dt * a2[i];
            }
            drift = drift.max((arm.energy(&q, &qd) - e0).abs());
        }
        assert!(drift < 1e-3 * e0.abs().max(1.0), "energy drift {drift} of {e0}");
    }

    #[test]
    fn plan_and_track_over_a_wall() {
        let arm = Arm3::six_axis();
        let obs = [Obstacle3::Box {
            min: [0.25, -0.04, 0.0],
            max: [0.95, 0.04, 0.55],
        }];
        let sp = Arm3Space {
            arm: &arm,
            obstacles: &obs,
            margin: 0.01,
        };
        let down = Some([0.0, 0.0, -1.0]);
        let qa = sp.ik_valid([0.55, -0.35, 0.15], down, 48, 1).expect("pick IK");
        let qb = sp.ik_valid([0.55, 0.35, 0.15], down, 48, 2).expect("place IK");
        let cfg = SamplingConfig {
            step: 0.3,
            goal_bias: 0.1,
            max_iters: 5000,
            goal_tolerance: 0.05,
            seed: 3,
        };
        let r = rrt_connect(&sp, &qa, &qb, &cfg);
        assert!(r.found());
        let path = shortcut(&sp, &r.path, 200, 4);
        assert!(path.windows(2).all(|w| sp.motion_valid(&w[0], &w[1])));
        let traj = JointTrajectory::new(path, 1.5, 4.0);
        let err = |c| {
            let res = simulate(
                &arm,
                &arm,
                &traj,
                &SimConfig {
                    controller: c,
                    ..Default::default()
                },
            );
            res.frames
                .iter()
                .map(|f| norm(sub(arm.kinematics(&f.q).tool, arm.kinematics(&f.q_ref).tool)))
                .fold(0.0, f64::max)
        };
        let (pd, ct) = (err(Controller::Pd), err(Controller::ComputedTorque));
        assert!(ct < 0.01, "computed torque max error {ct}");
        assert!(pd > 3.0 * ct, "PD {pd} vs computed torque {ct}");
        assert!(err(Controller::PdGravity) < pd);
    }
}
