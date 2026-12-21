//! Mission executive: the layer that keeps a robot working unattended.
//!
//! Each [`Robot`] works through a list of goals (patrol points, pick
//! locations, coverage waypoints) and, on top of plain path following:
//!
//! * **returns to a charger by itself** when the energy needed to get home
//!   (path distance from [`crate::grid::distance_field`] × safety factor +
//!   reserve) is about to exceed what is left, or when the next leg would make
//!   it so; it docks, charges to [`ReturnPolicy::resume_soc`] and resumes at the
//!   goal it left. Chargers are claimed on the shared [`Blackboard`] so two
//!   robots do not head for the same dock; after the last goal it goes home;
//! * **maps obstacles that are not on the floor plan** when its range sensor
//!   sees them, replans, and when the new plan turns back (a blocked aisle, a
//!   dead end) reverses along its trail until it has room to turn;
//! * **detects lack of progress** (something its sensor cannot see: glass,
//!   low pallets) and climbs a [`RecoveryLadder`]: wait, back up and mark the
//!   spot, back up further, finally skip the goal and ask for help;
//! * **notifies**: every decision is an [`Event`] sent to the fleet's
//!   [`Notifier`]s, and every obstacle it finds is posted on the
//!   [`Blackboard`] so the other robots replan around it before they get there.
//!
//! [`Fleet`] runs several robots on one map with a fixed time step. The
//! simulation is kinematic (constant speed, turning on the spot) and
//! deterministic, so the same mission logic can be tested and visualised
//! without a physics engine.
//!
//! ```
//! use robo_planning::events::{Callback, Event, MinSeverity, Severity, Throttle};
//! use robo_planning::mission::{Fleet, MissionConfig};
//! use robo_planning::{scenes, Pose2, Vec2};
//!
//! let mut fleet = Fleet::new(scenes::ops_floor(), MissionConfig::default());
//! let goals = vec![Vec2::new(18.5, 10.5), Vec2::new(4.5, 1.0)];
//! fleet.add_robot(Pose2::new(2.0, 3.0, 0.0), goals, 0.6); // 60 % charged
//! // operator pager: warnings and up, one per kind per robot per 30 s
//! fleet.add_sink(Box::new(MinSeverity {
//!     min: Severity::Warning,
//!     inner: Throttle::new(Callback(|e: &Event| println!("{}", e.to_json())), 30.0),
//! }));
//! assert!(fleet.run(900.0));
//! assert_eq!(fleet.robots[0].reached(), 2);
//! ```

use crate::battery::{Battery, BatteryModel, EnergyCheck, ReturnPolicy};
use crate::docking::{plan_dock, pre_dock_pose};
use crate::events::{AreaReport, Blackboard, Event, EventKind, Notifier, ReportReason};
use crate::geometry::{path_length, Map2D, Obstacle, Pose2, Vec2};
use crate::grid::{astar, distance_field, field_at, nearest_free, prune_line_of_sight, OccupancyGrid};
use crate::recovery::{backout_path, is_reversal, ProgressMonitor, RecoveryAction, RecoveryLadder};

/// An obstacle missing from the floor plan.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HiddenObstacle {
    /// shape
    pub obstacle: Obstacle,
    /// `true`: the range sensor sees it; `false`: only found by contact / no progress
    pub visible: bool,
}

/// The world the fleet works in.
#[derive(Debug, Clone, PartialEq)]
pub struct World {
    /// floor plan every robot starts with
    pub map: Map2D,
    /// obstacles that are there but not on the plan
    pub hidden: Vec<HiddenObstacle>,
    /// docked poses at the chargers (the robot faces the charger)
    pub chargers: Vec<Pose2>,
}

impl World {
    /// Floor plan plus hidden obstacles: what the robots actually collide with.
    pub fn true_map(&self) -> Map2D {
        let mut m = self.map.clone();
        m.obstacles.extend(self.hidden.iter().map(|h| h.obstacle));
        m
    }
}

/// Mission parameters.
#[derive(Debug, Clone, PartialEq)]
pub struct MissionConfig {
    /// robot radius [m]
    pub robot_radius_m: f64,
    /// cruise speed [m/s]
    pub speed_mps: f64,
    /// simulation / control period [s]
    pub dt_s: f64,
    /// planning grid resolution [m]
    pub grid_res_m: f64,
    /// range sensor reach [m]
    pub sensor_range_m: f64,
    /// distance of the pre-dock pose in front of a charger [m]
    pub dock_standoff_m: f64,
    /// battery
    pub battery: BatteryModel,
    /// when to go charging
    pub policy: ReturnPolicy,
    /// no-progress window [s]
    pub stuck_window_s: f64,
    /// progress required per window [m]
    pub stuck_min_progress_m: f64,
    /// clearance needed to turn on the spot; less means reverse out of dead ends [m]
    pub turn_clearance_m: f64,
    /// longest reverse out of a dead end [m]
    pub max_backout_m: f64,
    /// recovery behaviours
    pub ladder: RecoveryLadder,
    /// replan around obstacles the other robots reported on the blackboard
    pub share_reports: bool,
}

impl Default for MissionConfig {
    fn default() -> Self {
        Self {
            robot_radius_m: 0.35,
            speed_mps: 1.0,
            dt_s: 0.1,
            grid_res_m: 0.1,
            sensor_range_m: 2.0,
            dock_standoff_m: 1.0,
            battery: BatteryModel::default(),
            policy: ReturnPolicy::default(),
            stuck_window_s: 3.0,
            stuck_min_progress_m: 0.15,
            turn_clearance_m: 0.6,
            max_backout_m: 8.0,
            ladder: RecoveryLadder::default(),
            share_reports: true,
        }
    }
}

/// What a robot is doing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    /// driving to its next goal
    Working,
    /// driving to a charger
    Returning,
    /// docked, charging
    Charging,
    /// running a timed recovery behaviour
    Recovering,
    /// mission over, parked at a charger
    Done,
    /// cannot continue without an operator
    Stranded,
}

impl Mode {
    /// Upper-case label.
    pub fn label(self) -> &'static str {
        match self {
            Mode::Working => "WORKING",
            Mode::Returning => "RETURNING",
            Mode::Charging => "CHARGING",
            Mode::Recovering => "RECOVERING",
            Mode::Done => "DONE",
            Mode::Stranded => "STRANDED",
        }
    }
}

/// One robot and its mission state.
#[derive(Debug, Clone)]
pub struct Robot {
    /// id (index in the fleet)
    pub id: usize,
    /// pose
    pub pose: Pose2,
    /// battery
    pub battery: Battery,
    /// current mode
    pub mode: Mode,
    /// goals in order
    pub goals: Vec<Vec2>,
    /// index of the goal being worked on
    pub next_goal: usize,
    /// per goal: `Some(true)` reached, `Some(false)` skipped
    pub outcome: Vec<Option<bool>>,
    /// current path (starts where it was planned)
    pub path: Vec<Vec2>,
    /// index of the next path point to reach
    pub wp: usize,
    /// path points before this index are driven in reverse
    pub reverse_until: usize,
    /// positions driven through, oldest first
    pub trail: Vec<Vec2>,
    /// floor plan plus everything this robot has found or been told about
    pub known: Map2D,
    /// distance driven [m]
    pub odometer_m: f64,
    /// charger it is heading to / docked at
    pub charger: Option<usize>,
    grid: OccupancyGrid,
    home: Vec<f64>,
    discovered: Vec<bool>,
    board_seen: usize,
    monitor: ProgressMonitor,
    ladder: RecoveryLadder,
    wait_until: f64,
    resume_mode: Mode,
    started: bool,
    finished_goals: bool,
    blocked_by: Option<usize>,
    standoff: usize,
}

/// Another robot as seen by one robot.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Other {
    id: usize,
    pos: Vec2,
    /// not going to move by itself (charging, done, stranded, waiting)
    parked: bool,
}

type Out = Vec<Event>;

fn closest_point(o: &Obstacle, p: Vec2) -> Vec2 {
    match *o {
        Obstacle::Circle { center, radius_m } => {
            let d = p - center;
            let n = d.norm();
            if n < 1e-9 {
                center
            } else {
                center + d * (radius_m / n)
            }
        }
        Obstacle::Rect { min, max } => Vec2::new(p.x.clamp(min.x, max.x), p.y.clamp(min.y, max.y)),
    }
}

/// `p` if its cell is free, else the nearest free cell centre within `max_m`.
fn snap(grid: &OccupancyGrid, p: Vec2, max_m: f64) -> Option<Vec2> {
    let free = grid
        .cell_of(p)
        .is_some_and(|(x, y)| !grid.is_blocked(x as isize, y as isize));
    if free {
        Some(p)
    } else {
        nearest_free(grid, p, max_m)
    }
}

impl Robot {
    fn new(id: usize, start: Pose2, goals: Vec<Vec2>, soc: f64, world: &World, cfg: &MissionConfig) -> Self {
        let mut r = Self {
            id,
            pose: start,
            battery: Battery::new(cfg.battery, soc),
            mode: Mode::Working,
            outcome: vec![None; goals.len()],
            goals,
            next_goal: 0,
            path: Vec::new(),
            wp: 0,
            reverse_until: 0,
            trail: vec![start.pos()],
            known: world.map.clone(),
            odometer_m: 0.0,
            charger: None,
            grid: OccupancyGrid {
                width: 0,
                height: 0,
                resolution_m: cfg.grid_res_m,
                origin: world.map.min,
                occupied: Vec::new(),
            },
            home: Vec::new(),
            discovered: vec![false; world.hidden.len()],
            board_seen: 0,
            monitor: ProgressMonitor::new(cfg.stuck_window_s, cfg.stuck_min_progress_m),
            ladder: cfg.ladder.clone(),
            wait_until: 0.0,
            resume_mode: Mode::Working,
            started: false,
            finished_goals: false,
            blocked_by: None,
            standoff: 0,
        };
        r.rebuild(world, cfg);
        r
    }

    /// Goals reached so far.
    pub fn reached(&self) -> usize {
        self.outcome.iter().filter(|o| **o == Some(true)).count()
    }
    /// Goals skipped so far.
    pub fn skipped(&self) -> usize {
        self.outcome.iter().filter(|o| **o == Some(false)).count()
    }
    /// Path distance from the current position to the nearest charger [m].
    pub fn distance_home_m(&self, cfg: &MissionConfig) -> f64 {
        self.dist_home(self.pose.pos(), cfg)
    }
    /// Part of the path still to drive.
    pub fn remaining_path(&self) -> Vec<Vec2> {
        let mut v = vec![self.pose.pos()];
        v.extend_from_slice(&self.path[self.wp.min(self.path.len())..]);
        v
    }
    /// True when the robot is reversing.
    pub fn is_reversing(&self) -> bool {
        self.wp < self.reverse_until
    }
    /// Mission over (done or stranded).
    pub fn is_finished(&self) -> bool {
        matches!(self.mode, Mode::Done | Mode::Stranded)
    }

    fn dist_home(&self, p: Vec2, cfg: &MissionConfig) -> f64 {
        let d = field_at(&self.grid, &self.home, p);
        if d.is_finite() {
            return d + cfg.dock_standoff_m;
        }
        // own cell inside an inflated obstacle: use the nearest free cell
        nearest_free(&self.grid, p, 1.0).map_or(f64::INFINITY, |q| {
            field_at(&self.grid, &self.home, q) + q.dist(p) + cfg.dock_standoff_m
        })
    }

    fn rebuild(&mut self, world: &World, cfg: &MissionConfig) {
        self.grid = OccupancyGrid::from_map(&self.known, cfg.grid_res_m, cfg.robot_radius_m);
        let pre: Vec<Vec2> = world
            .chargers
            .iter()
            .map(|c| pre_dock_pose(*c, cfg.dock_standoff_m).pos())
            .collect();
        self.home = distance_field(&self.grid, &pre);
    }

    fn emit(&self, out: &mut Out, t: f64, kind: EventKind) {
        out.push(Event {
            t_s: t,
            robot: self.id,
            kind,
        });
    }

    /// A* on the known map from `from` (moved to the nearest free cell when it
    /// sits inside an inflated obstacle) to `to`, shortened by line of sight.
    fn plan(&self, from: Vec2, to: Vec2, cfg: &MissionConfig) -> Option<Vec<Vec2>> {
        let mut pts = vec![from];
        let free_cell = |p: Vec2| {
            self.grid
                .cell_of(p)
                .is_some_and(|(x, y)| !self.grid.is_blocked(x as isize, y as isize))
        };
        let s = if free_cell(from) {
            from
        } else {
            let q = nearest_free(&self.grid, from, 1.0)?;
            pts.push(q);
            q
        };
        let gp = astar(&self.grid, s, snap(&self.grid, to, 0.3)?)?;
        let pruned = prune_line_of_sight(&self.known, &gp.points, cfg.robot_radius_m);
        pts.extend(pruned.into_iter().skip(1));
        Some(pts)
    }

    fn set_path(&mut self, prefix: Vec<Vec2>, main: Vec<Vec2>) {
        self.reverse_until = prefix.len();
        let mut p = prefix;
        let skip = usize::from(
            p.last()
                .is_some_and(|l| main.first().is_some_and(|m| l.dist(*m) < 1e-9)),
        );
        p.extend(main.into_iter().skip(skip));
        // the first point is the robot's own position
        self.wp = usize::from(p.first().is_some_and(|f| f.dist(self.pose.pos()) < 1e-6));
        self.reverse_until = self.reverse_until.max(self.wp);
        self.path = p;
        self.monitor.reset();
    }

    fn remaining_m(&self) -> f64 {
        path_length(&self.remaining_path())
    }

    fn path_conflict(&self, o: &Obstacle, cfg: &MissionConfig) -> Option<Vec2> {
        let rem = self.remaining_path();
        for w in rem.windows(2) {
            let n = ((w[0].dist(w[1]) / 0.05).ceil() as usize).max(1);
            for k in 0..=n {
                let q = w[0].lerp(w[1], k as f64 / n as f64);
                if o.distance(q) <= cfg.robot_radius_m {
                    return Some(q);
                }
            }
        }
        None
    }

    /// Plans to the current goal, skipping unreachable ones; goes home after the last.
    /// `prefix` is driven in reverse first. With `dead_end_check`, a plan that
    /// turns back is preceded by reversing out along the trail.
    #[allow(clippy::too_many_arguments)]
    fn head_to_goal(
        &mut self,
        t: f64,
        world: &World,
        cfg: &MissionConfig,
        board: &mut Blackboard,
        out: &mut Out,
        prefix: Vec<Vec2>,
        dead_end_check: bool,
    ) {
        self.mode = Mode::Working;
        loop {
            if self.next_goal >= self.goals.len() {
                if !self.finished_goals {
                    self.finished_goals = true;
                    self.emit(
                        out,
                        t,
                        EventKind::MissionComplete {
                            reached: self.reached(),
                            skipped: self.skipped(),
                        },
                    );
                }
                self.start_return(t, world, cfg, board, out, prefix, false);
                return;
            }
            let g = self.goals[self.next_goal];
            let from = prefix.last().copied().unwrap_or(self.pose.pos());
            let Some(p) = self.plan(from, g, cfg) else {
                self.emit(
                    out,
                    t,
                    EventKind::NeedsAssistance {
                        at: g,
                        reason: "goal unreachable",
                    },
                );
                self.skip_goal(t, out);
                continue;
            };
            // look one leg ahead: can it do this leg and still get home?
            let leg = path_length(&p);
            let home_after = self.dist_home(g, cfg);
            if !cfg.policy.can_afford(&self.battery, leg, home_after) {
                if self.battery.soc() >= cfg.policy.resume_soc - 1e-6 {
                    self.emit(
                        out,
                        t,
                        EventKind::NeedsAssistance {
                            at: g,
                            reason: "goal beyond battery range",
                        },
                    );
                    self.skip_goal(t, out);
                    continue;
                }
                self.emit(
                    out,
                    t,
                    EventKind::BatteryLow {
                        soc: self.battery.soc(),
                    },
                );
                self.start_return(t, world, cfg, board, out, prefix, false);
                return;
            }
            if prefix.is_empty() && dead_end_check && is_reversal(self.pose, &p, 0.4, 2.0) {
                let back = backout_path(&self.known, &self.trail, cfg.turn_clearance_m, cfg.max_backout_m);
                if back.len() > 1 {
                    self.emit(
                        out,
                        t,
                        EventKind::DeadEnd {
                            at: self.pose.pos(),
                            backout_m: path_length(&back),
                        },
                    );
                    if let Some(p2) = self.plan(*back.last().unwrap(), g, cfg) {
                        self.set_path(back, p2);
                        return;
                    }
                }
            }
            self.set_path(prefix, p);
            return;
        }
    }

    fn skip_goal(&mut self, t: f64, out: &mut Out) {
        self.outcome[self.next_goal] = Some(false);
        self.emit(out, t, EventKind::GoalSkipped { goal: self.next_goal });
        self.next_goal += 1;
        self.ladder.reset();
    }

    #[allow(clippy::too_many_arguments)]
    fn start_return(
        &mut self,
        t: f64,
        world: &World,
        cfg: &MissionConfig,
        board: &mut Blackboard,
        out: &mut Out,
        prefix: Vec<Vec2>,
        quiet: bool,
    ) {
        board.release_chargers(self.id);
        let free = board.free_chargers(self.id);
        let from = prefix.last().copied().unwrap_or(self.pose.pos());
        let start = if self
            .grid
            .cell_of(from)
            .is_some_and(|(x, y)| !self.grid.is_blocked(x as isize, y as isize))
        {
            from
        } else {
            nearest_free(&self.grid, from, 1.0).unwrap_or(from)
        };
        let docks: Vec<Pose2> = free.iter().map(|&i| world.chargers[i]).collect();
        let plan = plan_dock(&self.known, start, &docks, cfg.robot_radius_m, cfg.dock_standoff_m);
        let Some(plan) = plan else {
            self.emit(
                out,
                t,
                EventKind::NeedsAssistance {
                    at: self.pose.pos(),
                    reason: "no reachable free charger",
                },
            );
            self.mode = Mode::Stranded;
            self.path.clear();
            return;
        };
        let ci = free[plan.charger];
        board.claim_charger(ci, self.id);
        self.charger = Some(ci);
        let mut main: Vec<Vec2> = vec![from];
        if start.dist(from) > 1e-9 {
            main.push(start);
        }
        main.extend(plan.path.iter().map(|p| Vec2::new(p.x, p.y)));
        if !quiet {
            self.emit(
                out,
                t,
                EventKind::ReturningToCharger {
                    charger: ci,
                    distance_m: path_length(&main),
                },
            );
        }
        self.mode = Mode::Returning;
        self.set_path(prefix, main);
    }

    fn replan(&mut self, t: f64, world: &World, cfg: &MissionConfig, board: &mut Blackboard, out: &mut Out) {
        if self.is_reversing() {
            // finish the reverse manoeuvre in progress (undocking, backing out) first
            let mut prefix = vec![self.pose.pos()];
            prefix.extend_from_slice(&self.path[self.wp..self.reverse_until]);
            match self.mode {
                Mode::Working => self.head_to_goal(t, world, cfg, board, out, prefix, false),
                Mode::Returning => self.start_return(t, world, cfg, board, out, prefix, true),
                _ => {}
            }
            return;
        }
        match self.mode {
            Mode::Working => self.head_to_goal(t, world, cfg, board, out, Vec::new(), true),
            Mode::Returning => {
                // dead ends matter on the way home too
                self.start_return(t, world, cfg, board, out, Vec::new(), true);
                if self.mode == Mode::Returning && is_reversal(self.pose, &self.remaining_path(), 0.4, 2.0) {
                    let back = backout_path(&self.known, &self.trail, cfg.turn_clearance_m, cfg.max_backout_m);
                    if back.len() > 1 {
                        self.emit(
                            out,
                            t,
                            EventKind::DeadEnd {
                                at: self.pose.pos(),
                                backout_m: path_length(&back),
                            },
                        );
                        self.start_return(t, world, cfg, board, out, back, true);
                    }
                }
            }
            _ => {}
        }
    }

    /// Replaces the stretch of path near the robot at `other` by a detour
    /// around it (planned on a copy of the known map; nothing is posted).
    fn detour_around(&mut self, other: Vec2, cfg: &MissionConfig) -> bool {
        let rem = crate::trajectory::densify(&self.remaining_path(), 0.2);
        let clear = 2.0 * cfg.robot_radius_m + 0.5;
        let Some(near) = (0..rem.len()).min_by(|a, b| rem[*a].dist(other).total_cmp(&rem[*b].dist(other))) else {
            return false;
        };
        let Some(k) = (near..rem.len()).find(|&k| rem[k].dist(other) > clear) else {
            return false; // it is parked on our goal: wait
        };
        let mut tmp = self.known.clone();
        // inflated by our radius this keeps more than the stop distance (2r + 0.1)
        tmp = tmp.circle(other.x, other.y, cfg.robot_radius_m + 0.25);
        let grid = OccupancyGrid::from_map(&tmp, cfg.grid_res_m, cfg.robot_radius_m);
        let p = self.pose.pos();
        let Some(s) = nearest_free(&grid, p, 1.0) else {
            return false;
        };
        let Some(gp) = snap(&grid, rem[k], 0.3).and_then(|g| astar(&grid, s, g)) else {
            return false;
        };
        let mut main = vec![p];
        main.extend(prune_line_of_sight(&tmp, &gp.points, cfg.robot_radius_m));
        main.extend_from_slice(&rem[k + 1..]);
        self.set_path(Vec::new(), main);
        true
    }

    fn sees(&self, o: &Obstacle, world: &World, cfg: &MissionConfig) -> bool {
        let p = self.pose.pos();
        let c = closest_point(o, p);
        let d = c.dist(p);
        if d > cfg.sensor_range_m {
            return false;
        }
        d < 0.1 || world.map.segment_free(p, p.lerp(c, (d - 0.05) / d), 0.0, 0.05)
    }

    fn add_known(&mut self, o: Obstacle) -> bool {
        if self.known.obstacles.contains(&o) {
            return false;
        }
        self.known.obstacles.push(o);
        true
    }

    /// Moves along the path; stops at contact with anything in `true_map`.
    fn advance(&mut self, dist: f64, true_map: &Map2D, others: &[Other], cfg: &MissionConfig) -> f64 {
        self.blocked_by = None;
        let mut left = dist;
        let mut moved = 0.0;
        while left > 1e-9 && self.wp < self.path.len() {
            let pos = self.pose.pos();
            let target = self.path[self.wp];
            let d = pos.dist(target);
            if d < 1e-9 {
                self.wp += 1;
                continue;
            }
            let step = left.min(d).min(0.05);
            let np = pos + (target - pos) * (step / d);
            if !true_map.is_free(np, cfg.robot_radius_m * 0.9) && true_map.clearance(np) < true_map.clearance(pos) {
                break; // bumper
            }
            let gap = 2.0 * cfg.robot_radius_m + 0.1;
            if let Some(o) = others
                .iter()
                .find(|o| np.dist(o.pos) < gap && np.dist(o.pos) < pos.dist(o.pos))
            {
                self.blocked_by = Some(o.id); // never drive into another robot
                break;
            }
            let dir = target - pos;
            let theta = if self.wp < self.reverse_until {
                (-dir.y).atan2(-dir.x)
            } else {
                dir.y.atan2(dir.x)
            };
            self.pose = Pose2::new(np.x, np.y, theta);
            left -= step;
            moved += step;
            if step >= d - 1e-12 {
                self.wp += 1;
            }
            if self.trail.last().is_none_or(|l| l.dist(np) >= 0.05) {
                self.trail.push(np);
            }
        }
        moved
    }

    #[allow(clippy::too_many_arguments)]
    fn step(
        &mut self,
        t: f64,
        world: &World,
        true_map: &Map2D,
        others: &[Other],
        cfg: &MissionConfig,
        board: &mut Blackboard,
        out: &mut Out,
    ) {
        let dt = cfg.dt_s;
        if !self.started {
            self.started = true;
            self.emit(
                out,
                t,
                EventKind::MissionStarted {
                    goals: self.goals.len(),
                },
            );
            self.head_to_goal(t, world, cfg, board, out, Vec::new(), false);
        }
        match self.mode {
            Mode::Done => {
                if self.charger.is_some() {
                    self.battery.charge(dt);
                }
                return;
            }
            Mode::Stranded => return,
            Mode::Charging => {
                self.battery.charge(dt);
                if self.battery.soc() >= cfg.policy.resume_soc - 1e-9 {
                    self.emit(
                        out,
                        t,
                        EventKind::Charged {
                            soc: self.battery.soc(),
                        },
                    );
                    board.release_chargers(self.id);
                    self.charger = None;
                    self.emit(out, t, EventKind::Resumed { goal: self.next_goal });
                    // undock: reverse straight out to the pre-dock pose first
                    let undock = vec![self.pose.pos(), pre_dock_pose(self.pose, cfg.dock_standoff_m).pos()];
                    self.head_to_goal(t, world, cfg, board, out, undock, false);
                }
                return;
            }
            Mode::Recovering => {
                self.battery.consume(0.0, dt);
                if t < self.wait_until {
                    return;
                }
                self.mode = self.resume_mode;
                self.monitor.reset();
            }
            _ => {}
        }

        // 1. sense obstacles that are not on the plan
        let mut blocked_at: Option<Vec2> = None;
        let mut changed = false;
        for k in 0..world.hidden.len() {
            let h = world.hidden[k];
            if self.discovered[k] || !h.visible || !self.sees(&h.obstacle, world, cfg) {
                continue;
            }
            self.discovered[k] = true;
            if self.add_known(h.obstacle) {
                changed = true;
                board.post(AreaReport {
                    obstacle: h.obstacle,
                    reported_by: self.id,
                    t_s: t,
                    reason: ReportReason::Seen,
                });
                if blocked_at.is_none() {
                    blocked_at = self.path_conflict(&h.obstacle, cfg);
                }
            }
        }
        // 2. what the others found
        let mut rerouted_by = None;
        let fresh: Vec<AreaReport> = board.since(self.board_seen).to_vec();
        self.board_seen = board.reports.len();
        let me = self.id;
        for r in fresh.iter().filter(|r| cfg.share_reports && r.reported_by != me) {
            if let Some(k) = world.hidden.iter().position(|h| h.obstacle == r.obstacle) {
                self.discovered[k] = true;
            }
            if self.add_known(r.obstacle) {
                changed = true;
                if rerouted_by.is_none() && self.path_conflict(&r.obstacle, cfg).is_some() {
                    rerouted_by = Some(r.reported_by);
                }
            }
        }
        if changed {
            self.rebuild(world, cfg);
        }
        if let Some(at) = blocked_at {
            self.emit(out, t, EventKind::PathBlocked { at });
            self.replan(t, world, cfg, board, out);
        } else if let Some(by) = rerouted_by {
            self.emit(out, t, EventKind::Rerouted { reported_by: by });
            self.replan(t, world, cfg, board, out);
        }

        // 3. energy
        if self.mode == Mode::Working {
            match cfg.policy.check(&self.battery, self.distance_home_m(cfg)) {
                EnergyCheck::Ok => {}
                c => {
                    self.emit(
                        out,
                        t,
                        EventKind::BatteryLow {
                            soc: self.battery.soc(),
                        },
                    );
                    if c == EnergyCheck::Critical {
                        self.emit(
                            out,
                            t,
                            EventKind::NeedsAssistance {
                                at: self.pose.pos(),
                                reason: "battery critical",
                            },
                        );
                    }
                    self.start_return(t, world, cfg, board, out, Vec::new(), false);
                }
            }
        }
        if self.is_finished() {
            return;
        }

        // 4. drive
        let moved = self.advance(cfg.speed_mps * dt, true_map, others, cfg);
        self.battery.consume(moved, dt);
        self.odometer_m += moved;
        if self.battery.is_empty() {
            self.emit(
                out,
                t,
                EventKind::NeedsAssistance {
                    at: self.pose.pos(),
                    reason: "battery empty",
                },
            );
            self.mode = Mode::Stranded;
            return;
        }

        // 5. arrival
        if self.wp >= self.path.len() {
            self.arrive(t, world, cfg, board, out);
            return;
        }

        // 6. progress
        if let Some(j) = self.blocked_by {
            // another robot in the way: the one with the higher id gives way by
            // detouring around it while the other waits; around a parked robot,
            // or after a long standoff, either one detours. Neither escalates.
            if self.monitor.update(t, self.remaining_m()) {
                self.monitor.reset();
                self.standoff += 1;
                if let Some(o) = others.iter().find(|o| o.id == j) {
                    if (self.id > j || o.parked || self.standoff >= 3) && self.detour_around(o.pos, cfg) {
                        self.emit(out, t, EventKind::GivingWay { to: j });
                    }
                }
            }
            return;
        }
        self.standoff = 0;
        if self.monitor.update(t, self.remaining_m()) {
            self.emit(
                out,
                t,
                EventKind::Stuck {
                    at: self.pose.pos(),
                    for_s: self.monitor.span_s(),
                },
            );
            self.monitor.reset();
            let (action, attempt) = self.ladder.escalate();
            self.emit(out, t, EventKind::Recovery { action, attempt });
            self.recover(action, t, world, cfg, board, out);
        }
    }

    fn arrive(&mut self, t: f64, world: &World, cfg: &MissionConfig, board: &mut Blackboard, out: &mut Out) {
        match self.mode {
            Mode::Working => {
                self.outcome[self.next_goal] = Some(true);
                self.emit(out, t, EventKind::GoalReached { goal: self.next_goal });
                self.next_goal += 1;
                self.ladder.reset();
                self.head_to_goal(t, world, cfg, board, out, Vec::new(), false);
            }
            Mode::Returning => {
                let ci = self.charger.unwrap_or(0);
                self.pose = world.chargers[ci];
                self.path.clear();
                self.wp = 0;
                self.ladder.reset();
                self.emit(out, t, EventKind::Docked { charger: ci });
                // after the last goal it stays parked (and keeps charging)
                self.mode = if self.finished_goals {
                    Mode::Done
                } else {
                    Mode::Charging
                };
            }
            _ => {}
        }
    }

    fn recover(
        &mut self,
        action: RecoveryAction,
        t: f64,
        world: &World,
        cfg: &MissionConfig,
        board: &mut Blackboard,
        out: &mut Out,
    ) {
        match action {
            RecoveryAction::Wait { s } => {
                self.resume_mode = self.mode;
                self.mode = Mode::Recovering;
                self.wait_until = t + s;
            }
            RecoveryAction::BackUpAndReplan { m } => {
                // what the bumper touched: hidden obstacles in contact, else a disc ahead
                let p = self.pose.pos();
                let mut marks: Vec<Obstacle> = world
                    .hidden
                    .iter()
                    .filter(|h| h.obstacle.distance(p) <= cfg.robot_radius_m + 0.1)
                    .map(|h| h.obstacle)
                    .collect();
                if marks.is_empty() {
                    let a = self.pose.theta_rad + if self.is_reversing() { std::f64::consts::PI } else { 0.0 };
                    let c = p + Vec2::new(a.cos(), a.sin()) * (cfg.robot_radius_m + 0.25);
                    marks.push(Obstacle::Circle {
                        center: c,
                        radius_m: 0.25,
                    });
                }
                let mut changed = false;
                for o in marks {
                    if let Some(k) = world.hidden.iter().position(|h| h.obstacle == o) {
                        self.discovered[k] = true;
                    }
                    if self.add_known(o) {
                        changed = true;
                        board.post(AreaReport {
                            obstacle: o,
                            reported_by: self.id,
                            t_s: t,
                            reason: ReportReason::Contact,
                        });
                    }
                }
                if changed {
                    self.rebuild(world, cfg);
                }
                let back = backout_path(&self.known, &self.trail, f64::INFINITY, m);
                let back = if back.len() > 1 { back } else { Vec::new() };
                match self.mode {
                    Mode::Returning => self.start_return(t, world, cfg, board, out, back, true),
                    _ => self.head_to_goal(t, world, cfg, board, out, back, false),
                }
            }
            RecoveryAction::RequestHelp => {
                self.emit(
                    out,
                    t,
                    EventKind::NeedsAssistance {
                        at: self.pose.pos(),
                        reason: "stuck, recovery exhausted",
                    },
                );
                if self.mode == Mode::Working {
                    self.skip_goal(t, out);
                    self.head_to_goal(t, world, cfg, board, out, Vec::new(), false);
                } else {
                    self.mode = Mode::Stranded;
                }
            }
        }
    }
}

/// Several robots on one map, sharing a [`Blackboard`] and notifiers.
pub struct Fleet {
    /// the world
    pub world: World,
    /// parameters shared by all robots
    pub cfg: MissionConfig,
    /// robots
    pub robots: Vec<Robot>,
    /// shared fleet memory
    pub board: Blackboard,
    /// every event so far
    pub log: Vec<Event>,
    /// simulation time [s]
    pub t_s: f64,
    sinks: Vec<Box<dyn Notifier>>,
    true_map: Map2D,
}

impl Fleet {
    /// Empty fleet.
    pub fn new(world: World, cfg: MissionConfig) -> Self {
        Self {
            board: Blackboard::new(world.chargers.len()),
            true_map: world.true_map(),
            world,
            cfg,
            robots: Vec::new(),
            log: Vec::new(),
            t_s: 0.0,
            sinks: Vec::new(),
        }
    }
    /// Adds a robot at `start` with `goals` and state of charge `soc`; returns its id.
    pub fn add_robot(&mut self, start: Pose2, goals: Vec<Vec2>, soc: f64) -> usize {
        let id = self.robots.len();
        self.robots
            .push(Robot::new(id, start, goals, soc, &self.world, &self.cfg));
        id
    }
    /// Adds a notification sink (operator console, pager, webhook bridge, ...).
    pub fn add_sink(&mut self, n: Box<dyn Notifier>) {
        self.sinks.push(n);
    }
    /// Puts an obstacle into the running world; the robots find it by themselves.
    pub fn add_hidden(&mut self, h: HiddenObstacle) {
        self.world.hidden.push(h);
        self.true_map = self.world.true_map();
        for r in &mut self.robots {
            r.discovered.push(false);
        }
    }
    /// Takes a hidden obstacle out of the running world and out of every map and
    /// report (an operator cleared it). Returns whether it was there.
    pub fn remove_hidden(&mut self, o: &Obstacle) -> bool {
        let Some(k) = self.world.hidden.iter().position(|h| h.obstacle == *o) else {
            return false;
        };
        self.world.hidden.remove(k);
        self.true_map = self.world.true_map();
        for r in &mut self.robots {
            r.discovered.remove(k);
            // `board_seen` indexes the reports: shift it by those dropped below
            let seen = &self.board.reports[..r.board_seen];
            r.board_seen -= seen.iter().filter(|a| a.obstacle == *o).count();
            let n = r.known.obstacles.len();
            r.known.obstacles.retain(|x| x != o);
            if r.known.obstacles.len() != n {
                r.rebuild(&self.world, &self.cfg);
            }
        }
        self.board.reports.retain(|a| a.obstacle != *o);
        true
    }
    /// Appends a goal to a robot's mission while it runs. A robot already
    /// parked after its last goal leaves the charger once charged.
    pub fn add_goal(&mut self, robot: usize, goal: Vec2) {
        let r = &mut self.robots[robot];
        r.goals.push(goal);
        r.outcome.push(None);
        r.finished_goals = false;
        if r.mode == Mode::Done {
            r.mode = Mode::Charging;
        }
    }
    /// Advances every robot by one control period.
    pub fn step(&mut self) {
        self.t_s += self.cfg.dt_s;
        for i in 0..self.robots.len() {
            let mut out = Vec::new();
            let others: Vec<Other> = self
                .robots
                .iter()
                .filter(|r| r.id != i)
                .map(|r| Other {
                    id: r.id,
                    pos: r.pose.pos(),
                    parked: !matches!(r.mode, Mode::Working | Mode::Returning),
                })
                .collect();
            self.robots[i].step(
                self.t_s,
                &self.world,
                &self.true_map,
                &others,
                &self.cfg,
                &mut self.board,
                &mut out,
            );
            for e in out {
                for s in &mut self.sinks {
                    s.notify(&e);
                }
                self.log.push(e);
            }
        }
    }
    /// True when every robot is done or stranded.
    pub fn all_finished(&self) -> bool {
        self.robots.iter().all(Robot::is_finished)
    }
    /// Steps until every robot finished or `t_max_s`; returns `all_finished()`.
    pub fn run(&mut self, t_max_s: f64) -> bool {
        while self.t_s < t_max_s && !self.all_finished() {
            self.step();
        }
        self.all_finished()
    }
    /// Events of one kind (by [`EventKind::key`]).
    pub fn events(&self, key: &str) -> Vec<&Event> {
        self.log.iter().filter(|e| e.kind.key() == key).collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::{FRAC_PI_2, PI};

    fn world() -> World {
        // 16 x 10 m hall; a wall at x = 8 with a door at the top and a narrow
        // 1.2 m corridor at the bottom; chargers on the left wall
        let map = Map2D::new(Vec2::new(0.0, 0.0), Vec2::new(16.0, 10.0))
            .rect(7.6, 1.6, 8.4, 7.6)
            .rect(7.6, 8.8, 8.4, 10.0)
            .rect(3.0, 0.0, 12.0, 0.4)
            .rect(3.0, 1.6, 7.6, 2.2)
            .rect(8.4, 1.6, 12.0, 2.2);
        World {
            map,
            hidden: Vec::new(),
            chargers: vec![Pose2::new(0.5, 5.0, PI), Pose2::new(0.5, 8.0, PI)],
        }
    }

    fn cfg() -> MissionConfig {
        MissionConfig {
            dt_s: 0.1,
            speed_mps: 1.5,
            ..Default::default()
        }
    }

    #[test]
    fn completes_patrol_and_parks_at_a_charger() {
        let mut f = Fleet::new(world(), cfg());
        f.add_robot(
            Pose2::new(2.0, 5.0, 0.0),
            vec![Vec2::new(14.0, 8.0), Vec2::new(14.0, 4.0), Vec2::new(4.0, 6.0)],
            1.0,
        );
        assert!(f.run(300.0));
        let r = &f.robots[0];
        assert_eq!(r.mode, Mode::Done);
        assert_eq!(r.reached(), 3);
        assert_eq!(f.events("mission_complete").len(), 1);
        assert_eq!(f.events("docked").len(), 1);
        let c = f.world.chargers[r.charger.unwrap()];
        assert!(r.pose.pos().dist(c.pos()) < 1e-9);
    }

    #[test]
    fn returns_to_charge_before_running_out_then_resumes() {
        let mut c = cfg();
        c.battery = BatteryModel {
            capacity_wh: 60.0,
            drive_wh_per_m: 1.0,
            idle_w: 0.0,
            charge_w: 2000.0,
        };
        let mut f = Fleet::new(world(), c);
        let goals = vec![
            Vec2::new(14.0, 9.0),
            Vec2::new(14.0, 3.0),
            Vec2::new(10.0, 6.0),
            Vec2::new(14.0, 9.0),
            Vec2::new(14.0, 3.0),
        ];
        f.add_robot(Pose2::new(2.0, 5.0, 0.0), goals, 0.6);
        assert!(f.run(600.0));
        let r = &f.robots[0];
        assert_eq!(r.reached(), 5, "{:#?}", f.log);
        assert!(!f.events("battery_low").is_empty());
        assert!(f.events("docked").len() >= 2);
        assert_eq!(f.events("resumed").len(), f.events("docked").len() - 1);
        assert!(f.events("needs_assistance").is_empty());
        // never ran below the reserve
        assert!(f
            .log
            .iter()
            .all(|e| !matches!(e.kind, EventKind::NeedsAssistance { .. })));
    }

    #[test]
    fn backs_out_of_a_blocked_corridor_and_warns_the_fleet() {
        let mut w = world();
        // a pallet closes the narrow corridor at the bottom
        w.hidden.push(HiddenObstacle {
            obstacle: Obstacle::Rect {
                min: Vec2::new(5.0, 0.4),
                max: Vec2::new(5.7, 1.6),
            },
            visible: true,
        });
        let mut c = cfg();
        c.turn_clearance_m = 0.7;
        c.sensor_range_m = 1.2;
        let mut f = Fleet::new(w, c);
        // robot 0 takes the corridor; robot 1 would take it later
        f.add_robot(Pose2::new(2.0, 1.0, 0.0), vec![Vec2::new(14.0, 1.0)], 1.0);
        f.add_robot(Pose2::new(1.0, 6.0, -FRAC_PI_2), vec![Vec2::new(11.5, 1.0)], 1.0);
        let ok = f.run(300.0);
        assert!(
            ok,
            "{}\n{:?} {:?}",
            f.log.iter().map(|e| e.message()).collect::<Vec<_>>().join("\n"),
            f.robots[0].pose,
            f.robots[1].pose
        );
        let de = f.events("dead_end");
        assert_eq!(de.len(), 1, "{:#?}", f.log);
        assert_eq!(de[0].robot, 0);
        assert!(f.events("path_blocked").iter().any(|e| e.robot == 0));
        assert!(f.events("rerouted").iter().any(|e| e.robot == 1), "{:#?}", f.log);
        assert_eq!(f.robots[0].reached(), 1);
        assert_eq!(f.robots[1].reached(), 1);
        // robot 1 never drove into the corridor
        assert!(f.robots[1].trail.iter().all(|p| p.y > 1.6 || p.x < 3.0 || p.x > 5.7));
        // the two robots parked at different chargers
        assert_ne!(f.robots[0].charger, f.robots[1].charger);
    }

    #[test]
    fn robots_never_touch_and_the_second_gives_way_head_on() {
        let mut f = Fleet::new(world(), cfg());
        // head-on through the door at the top
        f.add_robot(Pose2::new(5.0, 8.2, 0.0), vec![Vec2::new(12.0, 8.2)], 1.0);
        f.add_robot(Pose2::new(11.0, 8.2, PI), vec![Vec2::new(4.0, 8.2)], 1.0);
        let mut min_gap = f64::INFINITY;
        while f.t_s < 200.0 && !f.all_finished() {
            f.step();
            min_gap = min_gap.min(f.robots[0].pose.pos().dist(f.robots[1].pose.pos()));
        }
        assert!(f.all_finished(), "{:#?}", f.log);
        assert!(min_gap >= 2.0 * 0.35, "{min_gap}");
        assert_eq!(f.robots[0].reached() + f.robots[1].reached(), 2);
        let gw = f.events("giving_way");
        assert!(!gw.is_empty() && gw.iter().all(|e| e.robot == 1), "{:#?}", f.log);
    }

    #[test]
    fn obstacles_and_goals_can_change_while_running() {
        let mut f = Fleet::new(world(), cfg());
        let id = f.add_robot(Pose2::new(2.0, 1.0, 0.0), vec![Vec2::new(11.5, 1.0)], 1.0);
        f.run(1.0);
        let pallet = Obstacle::Rect {
            min: Vec2::new(6.0, 0.4),
            max: Vec2::new(6.7, 1.6),
        };
        f.add_hidden(HiddenObstacle {
            obstacle: pallet,
            visible: true,
        });
        f.run(4.0);
        assert!(f.robots[id].known.obstacles.contains(&pallet));
        assert_eq!(f.board.reports.len(), 1);
        assert!(f.remove_hidden(&pallet) && !f.remove_hidden(&pallet));
        assert!(!f.robots[id].known.obstacles.contains(&pallet));
        assert!(f.board.reports.is_empty());
        assert!(f.run(300.0));
        f.add_goal(id, Vec2::new(4.0, 6.0));
        assert!(!f.all_finished());
        assert!(f.run(1500.0));
        assert_eq!(f.robots[id].outcome, vec![Some(true); 2]);
    }

    /// Random obstacles and goals thrown into a running fleet: no panic, no
    /// robot inside an obstacle it could have avoided, no robots touching.
    #[test]
    fn survives_random_edits() {
        // 40 missions, spread over threads
        std::thread::scope(|sc| {
            for seed in 0..8 {
                sc.spawn(move || random_edits(seed, 5));
            }
        });
    }

    fn random_edits(seed: u64, rounds: usize) {
        let mut rng = crate::rng::Rng::new(5 + seed);
        for round in 0..rounds {
            let mut f = crate::scenes::ops_demo();
            for k in 0..2500 {
                f.step();
                let gap = f.robots[0].pose.pos().dist(f.robots[1].pose.pos());
                assert!(gap >= 0.7, "seed {seed} round {round}, t {:.1}: gap {gap}", f.t_s);
                if k % 60 != 0 {
                    continue;
                }
                let c = Vec2::new(rng.range(0.3, 19.7), rng.range(0.3, 11.7));
                match rng.range(0.0, 5.0) as usize {
                    0 | 1 => {
                        // never dropped onto a robot
                        let o = Obstacle::Circle {
                            center: c,
                            radius_m: rng.range(0.1, 0.8),
                        };
                        if f.robots.iter().all(|r| o.distance(r.pose.pos()) > 0.4) {
                            let visible = rng.range(0.0, 1.0) < 0.6;
                            f.add_hidden(HiddenObstacle { obstacle: o, visible });
                        }
                    }
                    2 => {
                        if let Some(h) = f.world.hidden.first().copied() {
                            f.remove_hidden(&h.obstacle);
                        }
                    }
                    3 => f.add_goal(k / 60 % 2, c),
                    _ => {}
                }
                for r in &f.robots {
                    assert!(r.pose.x.is_finite() && r.pose.y.is_finite());
                    if r.charger.is_none() {
                        let c = f.true_map.clearance(r.pose.pos());
                        assert!(c > 0.25, "seed {seed} round {round}, t {:.1}: clearance {c}", f.t_s);
                    }
                }
            }
        }
    }

    #[test]
    fn invisible_obstacle_is_found_by_contact_and_skipped_when_unreachable() {
        let mut w = world();
        // glass panel closing the door at the top; the corridor stays open
        w.hidden.push(HiddenObstacle {
            obstacle: Obstacle::Rect {
                min: Vec2::new(7.6, 7.6),
                max: Vec2::new(8.4, 8.8),
            },
            visible: false,
        });
        // goal inside an unmapped closed room: unreachable
        w.hidden.push(HiddenObstacle {
            obstacle: Obstacle::Circle {
                center: Vec2::new(5.0, 8.5),
                radius_m: 0.6,
            },
            visible: true,
        });
        let mut f = Fleet::new(w, cfg());
        let mut sink: Vec<Event> = Vec::new();
        f.add_sink(Box::new(crate::events::Callback(|e: &Event| {
            let _ = e.to_json();
        })));
        f.add_robot(
            Pose2::new(6.0, 8.2, 0.0),
            vec![Vec2::new(12.0, 8.2), Vec2::new(5.0, 8.5), Vec2::new(4.0, 4.0)],
            1.0,
        );
        let ok = f.run(400.0);
        assert!(
            ok,
            "{}\n{:?} {:?}",
            f.log.iter().map(|e| e.message()).collect::<Vec<_>>().join("\n"),
            f.robots[0].pose,
            f.robots[0].mode
        );
        sink.extend(f.log.iter().cloned());
        assert!(!f.events("stuck").is_empty(), "{sink:#?}");
        assert!(f.events("recovery").iter().any(|e| matches!(
            e.kind,
            EventKind::Recovery {
                action: RecoveryAction::BackUpAndReplan { .. },
                ..
            }
        )));
        let r = &f.robots[0];
        assert_eq!(r.outcome, vec![Some(true), Some(false), Some(true)], "{sink:#?}");
        assert!(f.events("needs_assistance").iter().any(|e| matches!(
            e.kind,
            EventKind::NeedsAssistance {
                reason: "goal unreachable",
                ..
            }
        )));
        assert_eq!(r.mode, Mode::Done);
    }
}
