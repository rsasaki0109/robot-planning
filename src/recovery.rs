//! Getting un-stuck: progress monitoring, dead-end detection and escalating
//! recovery behaviours.
//!
//! * [`ProgressMonitor`] flags a robot that has not shortened its remaining
//!   path for a while (blocked by something its sensors cannot see, oscillating
//!   between two plans, wheels slipping, ...).
//! * [`RecoveryLadder`] escalates through wait → back up and mark the spot
//!   blocked → back up further → ask for help, and resets on success.
//! * [`is_reversal`] and [`backout_path`] handle dead ends: when the new plan
//!   starts by turning back, a robot that cannot turn on the spot (cart, long
//!   footprint) first reverses along its own trail until there is room to turn.
//! * [`is_cul_de_sac`] tells from range readings that the robot is in a pocket
//!   that is only open behind it.

use crate::geometry::{normalize_angle, Map2D, Pose2, Vec2};
use std::collections::VecDeque;

/// Detects lack of progress along a path.
#[derive(Debug, Clone, PartialEq)]
pub struct ProgressMonitor {
    /// time window [s]
    pub window_s: f64,
    /// the remaining distance must shrink at least this much per window [m]
    pub min_progress_m: f64,
    samples: VecDeque<(f64, f64)>,
}

impl ProgressMonitor {
    /// Monitor requiring `min_progress_m` of progress every `window_s`.
    pub fn new(window_s: f64, min_progress_m: f64) -> Self {
        Self {
            window_s,
            min_progress_m,
            samples: VecDeque::new(),
        }
    }
    /// Forget the history (new plan, deliberate stop).
    pub fn reset(&mut self) {
        self.samples.clear();
    }
    /// Records the remaining distance at time `t_s`; returns `true` when the
    /// robot made less than `min_progress_m` of progress over the last window.
    pub fn update(&mut self, t_s: f64, remaining_m: f64) -> bool {
        self.samples.push_back((t_s, remaining_m));
        while self.samples.len() > 2 && self.samples[1].0 <= t_s - self.window_s {
            self.samples.pop_front();
        }
        let (t0, r0) = self.samples[0];
        if t_s - t0 < self.window_s {
            return false;
        }
        let best = self.samples.iter().map(|s| s.1).fold(f64::INFINITY, f64::min);
        r0 - best < self.min_progress_m
    }
    /// How long the window currently spans [s].
    pub fn span_s(&self) -> f64 {
        match (self.samples.front(), self.samples.back()) {
            (Some(a), Some(b)) => b.0 - a.0,
            _ => 0.0,
        }
    }
}

/// One recovery behaviour.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum RecoveryAction {
    /// stand still (a person or cart may move away by itself)
    Wait {
        /// seconds
        s: f64,
    },
    /// reverse along the trail, mark the spot ahead as blocked and replan
    BackUpAndReplan {
        /// distance to reverse [m]
        m: f64,
    },
    /// give up on the current goal and ask an operator
    RequestHelp,
}

impl RecoveryAction {
    /// Short label.
    pub fn label(&self) -> String {
        match self {
            RecoveryAction::Wait { s } => format!("wait {s:.0} s"),
            RecoveryAction::BackUpAndReplan { m } => format!("back up {m:.1} m and replan"),
            RecoveryAction::RequestHelp => "request help".to_string(),
        }
    }
}

/// Escalating list of recovery behaviours.
#[derive(Debug, Clone, PartialEq)]
pub struct RecoveryLadder {
    /// behaviours, tried in order; the last one repeats
    pub steps: Vec<RecoveryAction>,
    next: usize,
}

impl Default for RecoveryLadder {
    fn default() -> Self {
        Self::new(vec![
            RecoveryAction::Wait { s: 2.0 },
            RecoveryAction::BackUpAndReplan { m: 0.5 },
            RecoveryAction::BackUpAndReplan { m: 1.2 },
            RecoveryAction::RequestHelp,
        ])
    }
}

impl RecoveryLadder {
    /// Ladder with the given steps (must not be empty).
    pub fn new(steps: Vec<RecoveryAction>) -> Self {
        assert!(!steps.is_empty(), "recovery ladder needs at least one step");
        Self { steps, next: 0 }
    }
    /// Next behaviour to try and its 1-based attempt number.
    pub fn escalate(&mut self) -> (RecoveryAction, usize) {
        let i = self.next.min(self.steps.len() - 1);
        self.next += 1;
        (self.steps[i], self.next)
    }
    /// Back to the first step (call once progress resumes).
    pub fn reset(&mut self) {
        self.next = 0;
    }
    /// Attempts since the last reset.
    pub fn attempts(&self) -> usize {
        self.next
    }
}

/// True when `path` (starting at the robot) first heads more than
/// `max_turn_rad` away from `pose`'s heading, looking `lookahead_m` along it.
pub fn is_reversal(pose: Pose2, path: &[Vec2], lookahead_m: f64, max_turn_rad: f64) -> bool {
    let p0 = pose.pos();
    let Some(q) = path.iter().find(|q| q.dist(p0) >= lookahead_m).or(path.last()) else {
        return false;
    };
    if q.dist(p0) < 1e-6 {
        return false;
    }
    let d = *q - p0;
    normalize_angle(d.y.atan2(d.x) - pose.theta_rad).abs() > max_turn_rad
}

/// Points to reverse through, back along `trail` (oldest first, ends at the
/// robot), until there is room to turn on the spot: a clearance of at least
/// `turn_clearance_m` on the trail or a short side step (up to 0.75 m) off it. Stops
/// after `max_m` of trail regardless. The first point is the robot's position.
pub fn backout_path(map: &Map2D, trail: &[Vec2], turn_clearance_m: f64, max_m: f64) -> Vec<Vec2> {
    let Some(&start) = trail.last() else {
        return Vec::new();
    };
    let mut out = vec![start];
    if map.clearance(start) >= turn_clearance_m {
        return out;
    }
    let turn_spot = |p: Vec2| -> Option<Vec2> {
        let c = map.clearance(p);
        if c >= turn_clearance_m {
            return Some(p);
        }
        // the side step must not squeeze past anything tighter than here
        let margin = 0.9 * c.min(0.5 * turn_clearance_m);
        for r in [0.25, 0.5, 0.75] {
            for k in 0..8 {
                let a = std::f64::consts::FRAC_PI_4 * k as f64;
                let q = p + Vec2::new(a.cos(), a.sin()) * r;
                if map.clearance(q) >= turn_clearance_m && map.segment_free(p, q, margin, 0.05) {
                    return Some(q);
                }
            }
        }
        None
    };
    let mut driven = 0.0;
    for p in trail.iter().rev().skip(1) {
        let last = *out.last().unwrap();
        let d = last.dist(*p);
        if d < 1e-9 {
            continue;
        }
        if driven + d > max_m {
            out.push(last.lerp(*p, (max_m - driven) / d));
            break;
        }
        driven += d;
        out.push(*p);
        if let Some(q) = turn_spot(*p) {
            if q.dist(*p) > 1e-9 {
                out.push(q);
            }
            break;
        }
    }
    out
}

/// Free range along `n` evenly spaced rays from `p`, capped at `range_m`
/// (ray `k` points at angle `theta0 + 2 pi k / n`).
pub fn range_scan(map: &Map2D, p: Vec2, theta0: f64, n: usize, range_m: f64, step_m: f64) -> Vec<f64> {
    (0..n)
        .map(|k| {
            let a = theta0 + std::f64::consts::TAU * k as f64 / n as f64;
            let dir = Vec2::new(a.cos(), a.sin());
            let mut r = 0.0;
            while r < range_m {
                let q = p + dir * (r + step_m);
                if !map.is_free(q, 0.0) {
                    return r;
                }
                r += step_m;
            }
            range_m
        })
        .collect()
}

/// True when, seen from `pose`, every direction in which a disc of radius
/// `robot_radius_m` could travel `range_m` lies within `open_cone_rad` of
/// straight behind: the robot is in a pocket that is only open at its back.
pub fn is_cul_de_sac(map: &Map2D, pose: Pose2, robot_radius_m: f64, range_m: f64, open_cone_rad: f64) -> bool {
    let n = 48;
    let mut any_open = false;
    for k in 0..n {
        let rel = std::f64::consts::TAU * k as f64 / n as f64;
        let a = pose.theta_rad + rel;
        let end = pose.pos() + Vec2::new(a.cos(), a.sin()) * range_m;
        if map.segment_free(pose.pos(), end, robot_radius_m, 0.05) {
            any_open = true;
            if normalize_angle(rel - std::f64::consts::PI).abs() > open_cone_rad {
                return false;
            }
        }
    }
    any_open
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn monitor_flags_no_progress_only_after_a_window() {
        let mut m = ProgressMonitor::new(2.0, 0.2);
        let mut t = 0.0;
        while t < 1.9 {
            assert!(!m.update(t, 5.0));
            t += 0.1;
        }
        assert!(m.update(2.0, 5.0));
        m.reset();
        let mut t = 0.0;
        for k in 0..40 {
            assert!(!m.update(t, 10.0 - 0.1 * k as f64));
            t += 0.1;
        }
    }

    #[test]
    fn ladder_escalates_and_resets() {
        let mut l = RecoveryLadder::default();
        assert!(matches!(l.escalate().0, RecoveryAction::Wait { .. }));
        assert!(matches!(l.escalate().0, RecoveryAction::BackUpAndReplan { .. }));
        l.escalate();
        assert_eq!(l.escalate().0, RecoveryAction::RequestHelp);
        assert_eq!(l.escalate().0, RecoveryAction::RequestHelp);
        l.reset();
        assert!(matches!(l.escalate().0, RecoveryAction::Wait { .. }));
    }

    #[test]
    fn dead_end_backout_and_detection() {
        // a 1 m wide corridor closed at x = 8, opening into a hall at x < 3
        let map = Map2D::new(Vec2::new(0.0, 0.0), Vec2::new(10.0, 6.0))
            .rect(3.0, 0.0, 10.0, 2.5)
            .rect(3.0, 3.5, 10.0, 6.0)
            .rect(8.0, 2.5, 10.0, 3.5);
        let pose = Pose2::new(7.3, 3.0, 0.0);
        assert!(is_cul_de_sac(&map, pose, 0.3, 1.5, 0.6));
        assert!(!is_cul_de_sac(&map, Pose2::new(1.5, 3.0, 0.0), 0.3, 1.5, 0.6));
        let trail: Vec<Vec2> = (0..=60).map(|k| Vec2::new(1.3 + 0.1 * k as f64, 3.0)).collect();
        let back = backout_path(&map, &trail, 0.8, 10.0);
        let end = *back.last().unwrap();
        assert!(map.clearance(end) >= 0.8);
        assert!(end.x < 3.0 && end.x > 2.0, "{end:?}");
        // the way out starts behind the robot
        assert!(is_reversal(pose, &[pose.pos(), Vec2::new(2.0, 3.0)], 0.3, 2.0));
        assert!(!is_reversal(pose, &[pose.pos(), Vec2::new(7.8, 3.1)], 0.3, 2.0));
        let scan = range_scan(&map, pose.pos(), 0.0, 4, 3.0, 0.05);
        assert!(scan[0] < 0.8 && scan[2] > 2.9);
    }
}
