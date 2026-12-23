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
//! * **makes way**: robots never drive into each other; one drives around the
//!   other or, where there is no room for that, backs out to where it can pass;
//! * **waits its turn** when every charger is taken: it queues (lowest battery
//!   first, idle robots last) at a place where it blocks nobody, leaves work a
//!   little earlier when a wait is expected, and a robot that is charged and has
//!   nothing left to do clears the dock for the next one;
//! * **maps obstacles that are not on the floor plan** when its range sensor
//!   sees them, replans, and when the new plan turns back (a blocked aisle, a
//!   dead end) reverses along its trail until it has room to turn;
//! * **detects lack of progress** (something its sensor cannot see: glass,
//!   low pallets) and climbs a [`RecoveryLadder`]: wait, back up and mark the
//!   spot, back up further, finally skip the goal and ask for help;
//! * **shares the work** ([`MissionConfig::auto_assign`]): open jobs are spread
//!   over the fleet by [`crate::dispatch`] and again whenever something changes;
//!   the jobs of a stranded robot go to the others;
//! * **minds people** ([`crate::people`]): slows down near them, lets them
//!   cross, and drives around or backs out when somebody stays in the way;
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
use crate::dispatch::{assign, Worker};
use crate::docking::{plan_dock, pre_dock_pose, waiting_spots};
use crate::events::{AreaReport, Blackboard, Event, EventKind, Notifier, QueueEntry, ReportReason};
use crate::geometry::{path_length, point_segment_distance, Map2D, Obstacle, Pose2, Vec2};
use crate::grid::{astar, distance_field, field_at, nearest_free, prune_line_of_sight, OccupancyGrid};
use crate::people::{safe_speed, PeopleConfig, Person};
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
    /// where robots wait for a free charger; leave empty to let [`Fleet`] pick
    /// places that block nobody ([`waiting_spots`])
    pub waiting: Vec<Vec2>,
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
    /// wait for a taken charger and clear the dock when idle; off, a robot
    /// that finds no free charger asks for help
    pub charger_queue: bool,
    /// back out of the way when two robots cannot get past each other; off, they
    /// only try to drive around one another
    pub pull_over: bool,
    /// treat the goals of all robots as one pool of jobs and keep assigning them
    /// to whoever gets them done soonest; off, every robot keeps its own list
    pub auto_assign: bool,
    /// behaviour around people
    pub people: PeopleConfig,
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
            charger_queue: true,
            pull_over: true,
            auto_assign: false,
            people: PeopleConfig::default(),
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
    /// out of the way (or on the way there) to let another robot pass
    Yielding,
    /// waiting for a free charger, or driving to the place to wait
    Queued,
    /// mission over, driving away from a charger another robot needs
    Clearing,
    /// mission over, parked (at a charger unless another robot needed it)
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
            Mode::Yielding => "YIELDING",
            Mode::Queued => "QUEUED",
            Mode::Clearing => "CLEARING",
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
    /// charger it is backing out of; stays claimed until the lane is clear
    leaving: Option<usize>,
    /// got a new goal while parked: plan to it at the next step
    dispatch: bool,
    /// already asked for help with a critical battery while waiting
    called_critical: bool,
    blocked_by: Option<usize>,
    /// how often another robot has kept it from getting on, lately
    standoff: usize,
    /// last time another robot was in the way [s]
    blocked_t: f64,
    /// while yielding: the robot let through, and where the two met
    yield_to: Option<(usize, Vec2)>,
    /// leave the charger at this state of charge
    leave_soc: f64,
    /// held up by a person
    held: Held,
}

/// An encounter with a person who keeps the robot from getting on.
#[derive(Debug, Clone, Copy, Default)]
struct Held {
    since: f64,
    last: f64,
    next_try: f64,
    tries: usize,
    /// least way left to the goal so far [m]
    left_m: f64,
    active: bool,
    called: bool,
}

/// Another robot as seen by one robot.
#[derive(Debug, Clone, PartialEq)]
struct Other {
    id: usize,
    pos: Vec2,
    /// not going to move by itself (charging, done, stranded, waiting)
    parked: bool,
    /// has finished everything
    done: bool,
    /// on its way out of our way
    yielding: bool,
    /// where it is about to drive: the next [`LOOKAHEAD_M`] of its path
    ahead: Vec<Vec2>,
}

impl Other {
    /// A person as something to pull over for: assumed to go on straight ahead.
    fn person(k: usize, p: &Person) -> Self {
        Self {
            id: PERSON_ID + k,
            pos: p.pos,
            parked: false,
            done: false,
            yielding: false,
            ahead: (0..=20).map(|k| p.pos + p.facing * (0.2 * k as f64)).collect(),
        }
    }
    fn new(r: &Robot) -> Self {
        let parked = match r.mode {
            Mode::Working | Mode::Returning => false,
            Mode::Queued | Mode::Clearing | Mode::Yielding => r.wp >= r.path.len(),
            _ => true,
        };
        let mut ahead = Vec::new();
        if !parked {
            let path = crate::trajectory::densify(&r.remaining_path(), 0.2);
            let mut s = 0.0;
            for (k, p) in path.iter().enumerate() {
                s += if k > 0 { p.dist(path[k - 1]) } else { 0.0 };
                if s > LOOKAHEAD_M {
                    break;
                }
                ahead.push(*p);
            }
        }
        Self {
            id: r.id,
            pos: r.pose.pos(),
            parked,
            done: r.mode == Mode::Done,
            yielding: r.mode == Mode::Yielding,
            ahead,
        }
    }
}

/// How much of the other robots' paths a robot pulling over keeps clear [m].
const LOOKAHEAD_M: f64 = 10.0;
/// Longest wait for the other robot to pass [s].
const YIELD_MAX_S: f64 = 20.0;
/// Driving this long without another robot in the way ends a standoff [s].
const STANDOFF_OVER_S: f64 = 15.0;

/// Progress windows without getting past another robot before an operator is called.
const STANDOFF_HELP: usize = 10;

/// [`Other::id`] of the first person.
const PERSON_ID: usize = usize::MAX / 2;
/// A person in the way this long is worth a call [s].
const PERSON_HELP_S: f64 = 60.0;
/// An encounter with a person is over after this long without one [s].
const PERSON_OVER_S: f64 = 10.0;

/// A robot without jobs takes new ones without charging first above this.
const ON_CALL_SOC: f64 = 0.5;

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
            leaving: None,
            dispatch: false,
            called_critical: false,
            blocked_by: None,
            standoff: 0,
            blocked_t: 0.0,
            yield_to: None,
            leave_soc: cfg.policy.resume_soc,
            held: Held::default(),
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
        matches!(self.mode, Mode::Done | Mode::Stranded) && !self.dispatch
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
        board.leave_queue(self.id);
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
            // energy for waiting at a taken charger counts too, except that a
            // charged robot always goes when it could make it without the wait
            let charged = self.battery.soc() >= cfg.policy.resume_soc - 1e-6;
            let budget = if charged {
                self.battery
            } else {
                self.battery_after_wait(t, cfg, board)
            };
            if !cfg.policy.can_afford(&budget, leg, home_after) {
                if charged {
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

    /// Is there energy for the next goal and the way home from there?
    fn can_do_next(&self, t: f64, cfg: &MissionConfig, board: &Blackboard) -> bool {
        let Some(&g) = self.goals.get(self.next_goal) else {
            return true;
        };
        // one that cannot be reached is not a matter of charging
        self.plan(self.pose.pos(), g, cfg).is_none_or(|p| {
            // the undocking comes on top
            let leg = path_length(&p) + 2.0 * cfg.dock_standoff_m;
            cfg.policy
                .can_afford(&self.battery_after_wait(t, cfg, board), leg, self.dist_home(g, cfg))
        })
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
        // a charger it is just leaving is not its own any more
        let held = match self.leaving {
            Some(_) => None,
            None => board.charger_claims.iter().position(|c| *c == Some(self.id)),
        };
        board.release_chargers(self.id);
        self.leaving = None;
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
        let usable = self.reachable_chargers(start, world, cfg);
        let priority = self.charge_priority(cfg);
        let free: Vec<usize> = board
            .free_chargers(self.id)
            .into_iter()
            .filter(|i| usable.contains(i))
            // a replan on the way does not lose the turn
            .filter(|&i| held == Some(i) || board.ahead(i, self.id, priority) == 0)
            .collect();
        if cfg.charger_queue && free.is_empty() && !usable.is_empty() {
            let ahead = usable.iter().map(|&i| board.ahead(i, self.id, priority)).min();
            let known = board.queue.iter().any(|q| q.robot == self.id);
            board.enqueue(QueueEntry {
                robot: self.id,
                priority,
                usable,
            });
            if !known {
                self.emit(
                    out,
                    t,
                    EventKind::WaitingForCharger {
                        ahead: ahead.unwrap_or(0),
                    },
                );
            }
            self.charger = None;
            self.mode = Mode::Queued;
            if !self.drive_to_spot(world, cfg, board, prefix.clone()) {
                // nowhere better to go: wait here
                self.set_path(prefix, Vec::new());
            }
            return;
        }
        board.leave_queue(self.id);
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
            self.strand(board);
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

    /// What it is doing, or will go on with after yielding or recovering.
    fn task(&self) -> Mode {
        match self.mode {
            Mode::Yielding | Mode::Recovering => self.resume_mode,
            m => m,
        }
    }

    /// Goals up to here stay with the robot: finished ones and the one it is
    /// driving to.
    fn committed(&self) -> usize {
        let driving = self.started && self.task() == Mode::Working && self.next_goal < self.goals.len();
        self.next_goal + usize::from(driving)
    }

    /// Without jobs and with enough in the battery to start on one right away.
    fn on_call(&self) -> bool {
        self.finished_goals && self.battery.soc() >= ON_CALL_SOC
    }

    /// Swaps the goals it has not started on for `goals`.
    fn set_open_goals(&mut self, goals: Vec<Vec2>, cfg: &MissionConfig) {
        let keep = self.committed();
        self.goals.truncate(keep);
        self.goals.extend(goals);
        self.outcome.resize(keep, None);
        self.outcome.resize(self.goals.len(), None);
        let work = self.next_goal < self.goals.len();
        if work && self.finished_goals {
            let ready = self.on_call();
            self.finished_goals = false;
            match self.task() {
                Mode::Done if self.charger.is_some() => {
                    self.mode = Mode::Charging;
                    self.leave_soc = ON_CALL_SOC.min(cfg.policy.resume_soc);
                }
                Mode::Done | Mode::Clearing => self.dispatch = true,
                Mode::Returning | Mode::Queued => self.dispatch = ready,
                _ => {}
            }
        } else if !work && self.started && !self.finished_goals && self.task() != Mode::Working {
            // it was going to charge and carry on, now it can stay there
            self.finished_goals = true;
            if self.mode == Mode::Charging {
                self.mode = Mode::Done;
            }
        }
    }

    /// Stops for good and frees everything others may be waiting for.
    fn strand(&mut self, board: &mut Blackboard) {
        self.mode = Mode::Stranded;
        self.path.clear();
        self.wp = 0;
        self.reverse_until = 0;
        self.charger = None;
        self.leaving = None;
        board.release_chargers(self.id);
        board.leave_queue(self.id);
    }

    /// Chargers whose pre-dock pose can be reached from `from` on the known map.
    fn reachable_chargers(&self, from: Vec2, world: &World, cfg: &MissionConfig) -> Vec<usize> {
        let d = distance_field(&self.grid, &[from]);
        (0..world.chargers.len())
            .filter(|&i| {
                let p = pre_dock_pose(world.chargers[i], cfg.dock_standoff_m).pos();
                field_at(&self.grid, &d, p).is_finite()
            })
            .collect()
    }

    /// Place in the charger queue, lower first: the emptiest battery, but robots
    /// with nothing left to do go last unless they are about to run out.
    fn charge_priority(&self, cfg: &MissionConfig) -> f64 {
        let soc = self.battery.soc();
        let idle = self.finished_goals && soc > 2.0 * cfg.policy.reserve_soc;
        soc + f64::from(idle)
    }

    /// The battery less what waiting for a charger is expected to cost.
    fn battery_after_wait(&self, t: f64, cfg: &MissionConfig, board: &Blackboard) -> Battery {
        let mut b = self.battery;
        if cfg.charger_queue {
            let full = Battery::new(cfg.battery, cfg.policy.reserve_soc).time_to_soc_s(cfg.policy.resume_soc);
            let wait = board.expected_wait_s(self.id, t, full);
            let cost = cfg.battery.idle_w * wait / 3600.0 * cfg.policy.safety_factor;
            b.charge_wh = (b.charge_wh - cost).max(0.0);
        }
        b
    }

    /// Heads for the nearest free waiting place, keeping one it already has.
    fn drive_to_spot(&mut self, world: &World, cfg: &MissionConfig, board: &mut Blackboard, prefix: Vec<Vec2>) -> bool {
        let from = prefix.last().copied().unwrap_or(self.pose.pos());
        let mine = board.spots.iter().find(|s| s.0 == self.id).map(|s| s.1);
        let apart = 2.0 * cfg.robot_radius_m + 0.2;
        let mut spots: Vec<Vec2> = world
            .waiting
            .iter()
            .copied()
            .filter(|p| board.spots.iter().all(|s| s.0 == self.id || s.1.dist(*p) >= apart))
            .collect();
        spots.sort_by(|a, b| a.dist(from).total_cmp(&b.dist(from)));
        for p in mine.into_iter().chain(spots) {
            if let Some(path) = self.plan(from, p, cfg) {
                board.spots.retain(|s| s.0 != self.id);
                board.spots.push((self.id, p));
                self.set_path(prefix, path);
                return true;
            }
        }
        false
    }

    /// What is left of the reverse manoeuvre in progress, from the robot on.
    fn reverse_rest(&self) -> Vec<Vec2> {
        let mut prefix = Vec::new();
        if self.is_reversing() {
            prefix.push(self.pose.pos());
            prefix.extend_from_slice(&self.path[self.wp..self.reverse_until]);
        }
        prefix
    }

    /// Reverse path from the dock to the pre-dock pose.
    fn undock_path(&self, cfg: &MissionConfig) -> Vec<Vec2> {
        vec![self.pose.pos(), pre_dock_pose(self.pose, cfg.dock_standoff_m).pos()]
    }

    /// Keeps the shared charger state up to date: when the charger this robot
    /// holds will be free, its place in the queue, and the claim on a charger it
    /// has just left.
    fn update_board(&mut self, t: f64, world: &World, cfg: &MissionConfig, board: &mut Blackboard) {
        if let Some(c) = self.leaving {
            // off the lane between the dock and its pre-dock pose, or parked for good
            let dock = world.chargers[c];
            let pre = pre_dock_pose(dock, cfg.dock_standoff_m).pos();
            let off = point_segment_distance(self.pose.pos(), dock.pos(), pre);
            if off > 2.0 * cfg.robot_radius_m + 0.2 || self.mode == Mode::Done {
                board.release_chargers(self.id);
                self.leaving = None;
            }
        }
        if let Some(c) = board.charger_claims.iter().position(|c| *c == Some(self.id)) {
            let drive = self.remaining_m() / cfg.speed_mps;
            board.charger_free_at[c] = if self.leaving.is_some() {
                t
            } else {
                t + drive + self.battery.time_to_soc_s(cfg.policy.resume_soc)
            };
        }
        let priority = self.charge_priority(cfg);
        if let Some(q) = board.queue.iter_mut().find(|q| q.robot == self.id) {
            q.priority = priority;
        }
    }

    fn replan(&mut self, t: f64, world: &World, cfg: &MissionConfig, board: &mut Blackboard, out: &mut Out) {
        if self.mode == Mode::Yielding {
            self.mode = self.resume_mode;
            self.yield_to = None;
        }
        if self.is_reversing() {
            // finish the reverse manoeuvre in progress (undocking, backing out) first
            let prefix = self.reverse_rest();
            match self.mode {
                Mode::Working => self.head_to_goal(t, world, cfg, board, out, prefix, false),
                Mode::Returning | Mode::Queued => self.start_return(t, world, cfg, board, out, prefix, true),
                Mode::Clearing => {
                    self.drive_to_spot(world, cfg, board, prefix);
                }
                _ => {}
            }
            return;
        }
        match self.mode {
            Mode::Working => self.head_to_goal(t, world, cfg, board, out, Vec::new(), true),
            Mode::Queued => self.start_return(t, world, cfg, board, out, Vec::new(), true),
            Mode::Clearing => {
                self.drive_to_spot(world, cfg, board, Vec::new());
            }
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
    /// Drives to the nearest place that is off the paths of all other robots and
    /// waits there for `to` to pass; in reverse where there is no room to turn.
    fn pull_over(&mut self, t: f64, to: usize, others: &[Other], cfg: &MissionConfig) -> bool {
        let r = cfg.robot_radius_m;
        let mut tmp = self.known.clone();
        for o in others {
            tmp = tmp.circle(o.pos.x, o.pos.y, r + 0.15);
        }
        let grid = OccupancyGrid::from_map(&tmp, cfg.grid_res_m, r);
        let p = self.pose.pos();
        let Some(s) = nearest_free(&grid, p, 1.0) else {
            return false;
        };
        let d = distance_field(&grid, &[s]);
        let mut order: Vec<usize> = (0..d.len()).filter(|&i| d[i] < LOOKAHEAD_M).collect();
        order.sort_by(|a, b| d[*a].total_cmp(&d[*b]));
        let clear = 2.0 * r + 0.2;
        let bay = order
            .into_iter()
            .map(|i| grid.cell_center(i % grid.width, i / grid.width))
            .find(|c| others.iter().all(|o| o.ahead.iter().all(|q| q.dist(*c) >= clear)));
        let Some(gp) = bay.and_then(|b| astar(&grid, s, b)) else {
            return false;
        };
        let mut path = vec![p];
        path.extend(prune_line_of_sight(&tmp, &gp.points, r));
        let first = path.iter().find(|q| q.dist(p) > 0.05).map_or(0.0, |q| {
            (q.x - p.x) * self.pose.theta_rad.cos() + (q.y - p.y) * self.pose.theta_rad.sin()
        });
        if first < 0.0 && self.known.clearance(p) < cfg.turn_clearance_m {
            self.set_path(path, Vec::new());
        } else {
            self.set_path(Vec::new(), path);
        }
        self.resume_mode = self.mode;
        self.mode = Mode::Yielding;
        self.yield_to = Some((to, p));
        self.wait_until = t + YIELD_MAX_S;
        true
    }

    /// Drives around `other` with `keep` metres between the centres.
    /// `parked`: robots that will not move out of the way either. Refuses if
    /// that takes more than `max_extra_m`, or energy needed to get home.
    fn detour_around(
        &mut self,
        other: Vec2,
        keep: f64,
        parked: &[Vec2],
        max_extra_m: f64,
        cfg: &MissionConfig,
    ) -> bool {
        let rem = crate::trajectory::densify(&self.remaining_path(), 0.2);
        let clear = keep + 0.25;
        let Some(near) = (0..rem.len()).min_by(|a, b| rem[*a].dist(other).total_cmp(&rem[*b].dist(other))) else {
            return false;
        };
        let clear_of_all = |k: &usize| parked.iter().all(|o| rem[*k].dist(*o) > clear);
        let last = rem.len() - 1;
        let k = (near..rem.len())
            .find(|k| rem[*k].dist(other) > clear && clear_of_all(k))
            // the end of the path may be closer, as long as we can stand there
            .or_else(|| (rem[last].dist(other) > keep - 0.05).then_some(last));
        let Some(k) = k else {
            return false; // it is parked on our goal: wait
        };
        let mut tmp = self.known.clone();
        for o in parked.iter().filter(|o| o.dist(other) > 1e-9) {
            tmp = tmp.circle(o.x, o.y, cfg.robot_radius_m + 0.25);
        }
        // inflated by our radius this makes `keep`
        tmp = tmp.circle(other.x, other.y, keep - cfg.robot_radius_m);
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
        let len = |p: &[Vec2]| p.windows(2).map(|w| w[0].dist(w[1])).sum::<f64>();
        let mut home = self.distance_home_m(cfg);
        // on the way home, detours on top of detours must not go unnoticed
        let returning = self.task() == Mode::Returning;
        let direct = if returning { home.min(len(&rem)) } else { len(&rem) };
        let extra = len(&main) - direct;
        home += extra;
        let left = self.battery.charge_wh - home * cfg.battery.drive_wh_per_m;
        if extra > max_extra_m || (extra > 2.0 && left < cfg.policy.critical_soc * cfg.battery.capacity_wh) {
            return false;
        }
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
    fn advance(
        &mut self,
        dist: f64,
        true_map: &Map2D,
        others: &[Other],
        people: &[Person],
        cfg: &MissionConfig,
    ) -> f64 {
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
            let touches = |p: &Person| {
                let d = np.dist(p.pos);
                d < cfg.robot_radius_m + p.radius_m && d < pos.dist(p.pos)
            };
            if people.iter().any(touches) {
                break; // bumper, too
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
        people: &[Person],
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
        if self.dispatch {
            self.dispatch = false;
            let prefix = self.reverse_rest();
            self.head_to_goal(t, world, cfg, board, out, prefix, false);
        }
        self.update_board(t, world, cfg, board);
        match self.mode {
            Mode::Done => {
                let Some(c) = self.charger else {
                    // parked away from the chargers: top up before it gets critical
                    self.battery.consume(0.0, dt);
                    if cfg.policy.check(&self.battery, self.distance_home_m(cfg)) != EnergyCheck::Ok {
                        self.start_return(t, world, cfg, board, out, Vec::new(), false);
                    }
                    return;
                };
                self.battery.charge(dt);
                let charged = self.battery.soc() >= cfg.policy.resume_soc - 1e-9;
                let waiting = board.queue.iter().filter(|q| q.usable.contains(&c)).count();
                let free = board.charger_claims.iter().filter(|c| c.is_none()).count();
                // idle robots also make way half charged for one that needs it more
                let soc = self.battery.soc();
                let urgent = soc > 2.0 * cfg.policy.reserve_soc
                    && board
                        .queue
                        .iter()
                        .any(|q| q.usable.contains(&c) && q.priority + 0.2 <= soc);
                if cfg.charger_queue && (charged || urgent) && waiting > free {
                    let undock = self.undock_path(cfg);
                    if self.drive_to_spot(world, cfg, board, undock) {
                        self.emit(out, t, EventKind::ChargerYielded { charger: c });
                        self.charger = None;
                        self.leaving = Some(c);
                        self.mode = if charged {
                            Mode::Clearing
                        } else {
                            // back in the queue for the rest
                            board.enqueue(QueueEntry {
                                robot: self.id,
                                priority: self.charge_priority(cfg),
                                usable: self.reachable_chargers(self.pose.pos(), world, cfg),
                            });
                            Mode::Queued
                        };
                    }
                }
                return;
            }
            Mode::Stranded => return,
            Mode::Charging => {
                self.battery.charge(dt);
                if self.battery.soc() >= self.leave_soc - 1e-9 {
                    if self.leave_soc < cfg.policy.resume_soc && !self.can_do_next(t, cfg, board) {
                        // not enough for this job yet
                        self.leave_soc = cfg.policy.resume_soc;
                        return;
                    }
                    self.leave_soc = cfg.policy.resume_soc;
                    self.emit(
                        out,
                        t,
                        EventKind::Charged {
                            soc: self.battery.soc(),
                        },
                    );
                    self.leaving = self.charger.take();
                    self.emit(out, t, EventKind::Resumed { goal: self.next_goal });
                    // undock: reverse straight out to the pre-dock pose first
                    let undock = self.undock_path(cfg);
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
            Mode::Yielding => {
                self.blocked_t = t;
                if self.yield_to.is_some_and(|(id, _)| id >= PERSON_ID) {
                    self.held.last = t; // still the same encounter
                }
                // the other one is past the place where they met, or not coming
                let clear = 2.0 * cfg.robot_radius_m + 0.2;
                let passed = self.yield_to.is_none_or(|(id, met)| {
                    if id >= PERSON_ID {
                        // people are not predictable that far: room enough will do
                        return people.get(id - PERSON_ID).is_none_or(|p| {
                            let v = met - p.pos;
                            p.pos.dist(met) > 1.5 && (v.x * p.facing.x + v.y * p.facing.y) < 0.0
                        });
                    }
                    others
                        .iter()
                        .find(|o| o.id == id)
                        .is_none_or(|o| o.parked || o.ahead.iter().all(|q| q.dist(met) > clear))
                });
                if passed || t >= self.wait_until {
                    self.replan(t, world, cfg, board, out);
                }
            }
            Mode::Queued => {
                // its turn?
                let entry = board.queue.iter().find(|q| q.robot == self.id);
                let turn = entry.is_none_or(|q| {
                    q.usable
                        .iter()
                        .any(|&i| board.charger_claims[i].is_none() && board.ahead(i, q.robot, q.priority) == 0)
                });
                if turn {
                    let prefix = self.reverse_rest();
                    self.start_return(t, world, cfg, board, out, prefix, false);
                } else if self.battery.soc() <= cfg.policy.critical_soc && !self.called_critical {
                    self.called_critical = true;
                    self.emit(
                        out,
                        t,
                        EventKind::NeedsAssistance {
                            at: self.pose.pos(),
                            reason: "battery critical while waiting for a charger",
                        },
                    );
                }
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
        } else if changed && self.mode == Mode::Queued {
            // other chargers may be reachable now
            self.replan(t, world, cfg, board, out);
        }

        // 3. energy
        if self.mode == Mode::Working {
            let budget = self.battery_after_wait(t, cfg, board);
            match cfg.policy.check(&budget, self.distance_home_m(cfg)) {
                EnergyCheck::Ok => {}
                c => {
                    self.emit(
                        out,
                        t,
                        EventKind::BatteryLow {
                            soc: self.battery.soc(),
                        },
                    );
                    if c == EnergyCheck::Critical && self.battery.soc() <= cfg.policy.critical_soc {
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
        let seen: Vec<Person> = if cfg.people.enabled {
            let here = self.pose.pos();
            let sees =
                |p: &&Person| p.pos.dist(here) <= cfg.people.range_m && world.map.segment_free(here, p.pos, 0.0, 0.1);
            people.iter().filter(sees).cloned().collect()
        } else {
            Vec::new()
        };
        let (speed, person) = safe_speed(
            &self.remaining_path(),
            cfg.robot_radius_m,
            cfg.speed_mps,
            &seen,
            &cfg.people,
        );
        let moved = self.advance(speed * dt, true_map, others, people, cfg);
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
            self.strand(board);
            return;
        }

        // 5. arrival
        if self.wp >= self.path.len() {
            self.arrive(t, world, cfg, board, out);
            return;
        }

        // 6. people in the way: they are not obstacles, and waiting is not being stuck
        if speed < 0.25 * cfg.speed_mps {
            if let Some(p) = person.map(|k| &seen[k]) {
                self.hold_for(t, p, people, others, cfg, out);
                return;
            }
        }

        // 7. progress
        if let Some(j) = self.blocked_by {
            // another robot in the way: the one with the higher id gives way by
            // detouring around it while the other waits; around a parked robot,
            // or after a long standoff, either one detours. When that does not
            // help, one of them backs out to where the other can pass. If it
            // still goes on, the operator hears about it once.
            self.blocked_t = t;
            if self.monitor.update(t, self.remaining_m()) {
                self.monitor.reset();
                self.standoff += 1;
                let goal = self.goals.get(self.next_goal).copied();
                let taken = self.mode == Mode::Working
                    && others.iter().any(|o| {
                        o.id == j && o.done && goal.is_some_and(|g| g.dist(o.pos) < 2.0 * cfg.robot_radius_m + 0.1)
                    });
                if self.standoff >= 5 && taken {
                    // a robot that is done is parked on this goal for good
                    self.skip_goal(t, out);
                    self.standoff = 0;
                    self.head_to_goal(t, world, cfg, board, out, Vec::new(), false);
                    return;
                }
                if self.standoff == STANDOFF_HELP {
                    self.emit(
                        out,
                        t,
                        EventKind::NeedsAssistance {
                            at: self.pose.pos(),
                            reason: "blocked by another robot",
                        },
                    );
                }
                if let Some(o) = others.iter().find(|o| o.id == j) {
                    let mine = self.id > j || self.standoff >= 5;
                    if self.mode == Mode::Yielding {
                        // no way out here: try again from the start
                        self.replan(t, world, cfg, board, out);
                    } else if o.yielding && !o.parked {
                        // it is already making room
                    } else if cfg.pull_over
                        && !o.parked
                        && mine
                        && self.standoff >= 3
                        && self.pull_over(t, j, others, cfg)
                    {
                        self.emit(out, t, EventKind::PullingOver { to: j });
                    } else if self.id > j || o.parked || self.standoff >= 3 {
                        let parked: Vec<Vec2> = others.iter().filter(|o| o.parked).map(|o| o.pos).collect();
                        // more than the stop distance (2r + 0.1)
                        let keep = 2.0 * cfg.robot_radius_m + 0.25;
                        if self.detour_around(o.pos, keep, &parked, f64::INFINITY, cfg)
                            || self.detour_around(o.pos, keep, &[], f64::INFINITY, cfg)
                        {
                            self.emit(out, t, EventKind::GivingWay { to: j });
                        }
                    }
                }
            }
            return;
        }
        if t - self.blocked_t > STANDOFF_OVER_S {
            self.standoff = 0;
        }
        if self.mode == Mode::Yielding && self.monitor.update(t, self.remaining_m()) {
            self.replan(t, world, cfg, board, out);
            return;
        }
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

    /// Waits for a person, and after a while finds a way around them or makes room.
    fn hold_for(
        &mut self,
        t: f64,
        person: &Person,
        people: &[Person],
        others: &[Other],
        cfg: &MissionConfig,
        out: &mut Out,
    ) {
        self.monitor.reset();
        // getting on between people is not being held up
        let left = self.remaining_m();
        let gets_on = self.mode != Mode::Yielding && left < self.held.left_m - 1.0;
        if !self.held.active || gets_on || t - self.held.last > PERSON_OVER_S {
            self.held = Held {
                since: t,
                next_try: t + cfg.people.wait_s,
                left_m: if self.mode == Mode::Yielding {
                    f64::INFINITY
                } else {
                    left
                },
                active: true,
                ..Held::default()
            };
        }
        self.held.last = t;
        if t - self.held.since > PERSON_HELP_S && !self.held.called {
            self.held.called = true;
            self.emit(
                out,
                t,
                EventKind::NeedsAssistance {
                    at: self.pose.pos(),
                    reason: "a person has been in the way for a minute",
                },
            );
        }
        if t < self.held.next_try || self.mode == Mode::Yielding {
            return;
        }
        self.held.tries += 1;
        // less and less often: driving to and fro costs energy
        self.held.next_try = t + cfg.people.wait_s * (self.held.tries as f64).min(5.0);
        if self.held.tries == 1 {
            self.emit(out, t, EventKind::PersonInTheWay { action: "waiting" });
        }
        let parked: Vec<Vec2> = others.iter().filter(|o| o.parked).map(|o| o.pos).collect();
        // a way around is worth as much time as the wait so far
        let extra = 1.0 + cfg.speed_mps * (t - self.held.since);
        // the other people around, too, if there is a way past all of them
        let mut standing = parked.clone();
        let near = |p: &&Person| p.pos != person.pos && p.pos.dist(self.pose.pos()) < cfg.people.range_m;
        standing.extend(people.iter().filter(near).map(|p| p.pos));
        let keep = cfg.robot_radius_m + person.radius_m + cfg.people.stop_m + 0.05;
        if self.is_reversing() {
            // undocking or backing out: only waiting helps
        } else if self.detour_around(person.pos, keep, &standing, extra, cfg)
            || self.detour_around(person.pos, keep, &parked, extra, cfg)
        {
            self.emit(
                out,
                t,
                EventKind::PersonInTheWay {
                    action: "driving around",
                },
            );
        } else if cfg.pull_over {
            let k = people.iter().position(|p| p.pos == person.pos).unwrap_or(0);
            let mut all = others.to_vec();
            all.push(Other::person(k, person));
            if self.pull_over(t, PERSON_ID + k, &all, cfg) {
                self.emit(out, t, EventKind::PersonInTheWay { action: "making room" });
            }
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
                self.called_critical = false;
                // after the last goal it stays parked (and keeps charging)
                self.mode = if self.finished_goals {
                    Mode::Done
                } else {
                    Mode::Charging
                };
            }
            // at the waiting place: the turn is checked at every step
            Mode::Queued => self.monitor.reset(),
            Mode::Clearing => self.mode = Mode::Done,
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
                    Mode::Returning | Mode::Queued => self.start_return(t, world, cfg, board, out, back, true),
                    Mode::Clearing => {
                        self.drive_to_spot(world, cfg, board, back);
                    }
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
                    self.strand(board);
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
    auto_waiting: bool,
    /// something changed that may call for another assignment
    reassign: bool,
    /// jobs robots have given up on, `(robot, job)`
    refused: Vec<(usize, Vec2)>,
    /// distance fields around jobs, valid for this many reports
    fields: (usize, Vec<(Vec2, Vec<f64>)>),
    /// people walking around
    pub people: Vec<Person>,
    /// how often a robot has driven into a person
    pub contacts: usize,
    /// least distance between a person and a moving robot so far [m]
    pub closest_person_m: f64,
    touching: Vec<(usize, usize)>,
    /// the true map inflated for people
    walkable: Option<OccupancyGrid>,
}

impl Fleet {
    /// Empty fleet.
    pub fn new(world: World, cfg: MissionConfig) -> Self {
        Self {
            board: Blackboard::new(world.chargers.len()),
            true_map: world.true_map(),
            auto_waiting: world.waiting.is_empty(),
            reassign: true,
            refused: Vec::new(),
            fields: (0, Vec::new()),
            people: Vec::new(),
            contacts: 0,
            closest_person_m: f64::INFINITY,
            touching: Vec::new(),
            walkable: None,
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
        self.pick_waiting_spots();
        self.reassign = true;
        id
    }
    /// One waiting place per robot, unless the world came with its own.
    fn pick_waiting_spots(&mut self) {
        if !self.auto_waiting || !self.cfg.charger_queue {
            return;
        }
        let goals: Vec<Vec2> = self.robots.iter().flat_map(|r| r.goals.iter().copied()).collect();
        self.world.waiting = waiting_spots(
            &self.world.map,
            &self.world.chargers,
            self.cfg.robot_radius_m,
            self.cfg.dock_standoff_m,
            &goals,
            self.robots.len(),
        );
    }
    /// Adds somebody who walks through `route` over and over.
    pub fn add_person(&mut self, route: Vec<Vec2>, speed_mps: f64) {
        self.people.push(Person::new(route, speed_mps));
    }
    /// Adds `n` people with random routes, away from the docks and the robots.
    pub fn add_people(&mut self, n: usize, seed: u64) {
        let mut rng = crate::rng::Rng::new(seed);
        let (lo, hi) = (self.world.map.min, self.world.map.max);
        for _ in 0..n {
            let mut route: Vec<Vec2> = Vec::new();
            for _ in 0..2000 {
                let p = Vec2::new(rng.range(lo.x, hi.x), rng.range(lo.y, hi.y));
                let ok = self.true_map.is_free(p, 0.5)
                    && self.world.chargers.iter().all(|c| c.pos().dist(p) > 2.5)
                    && self.robots.iter().all(|r| r.pose.pos().dist(p) > 1.5)
                    && route.last().is_none_or(|q| q.dist(p) > 3.0);
                if ok {
                    route.push(p);
                }
                if route.len() == 4 {
                    break;
                }
            }
            let speed = rng.range(0.7, 1.2);
            if !route.is_empty() {
                self.add_person(route, speed);
            }
        }
    }
    /// Lets everybody walk on and watches the distance to the robots.
    /// `before`: where the robots were a step ago.
    fn walk(&mut self, before: &[Vec2]) {
        if self.people.is_empty() {
            return;
        }
        let r = self.cfg.robot_radius_m;
        let mut touching = Vec::new();
        for (i, b) in before.iter().enumerate() {
            let p = self.robots[i].pose.pos();
            let moved = p.dist(*b);
            for (k, q) in self.people.iter().enumerate() {
                let gap = q.pos.dist(p) - r - q.radius_m;
                if moved > 0.02 {
                    self.closest_person_m = self.closest_person_m.min(gap.max(0.0));
                }
                let was = self.touching.contains(&(i, k));
                if gap < 0.06 && (was || q.pos.dist(p) < q.pos.dist(*b)) {
                    touching.push((i, k));
                }
            }
        }
        for (i, k) in touching.clone() {
            if !self.touching.contains(&(i, k)) {
                self.contacts += 1;
                let at = self.robots[i].pose.pos();
                self.notify(i, EventKind::TouchedPerson { at });
            }
        }
        self.touching = touching;
        let radius = self.people[0].radius_m;
        let grid = self
            .walkable
            .get_or_insert_with(|| OccupancyGrid::from_map(&self.true_map, 0.1, radius + 0.05));
        let robots: Vec<(Vec2, f64)> = self.robots.iter().map(|x| (x.pose.pos(), r)).collect();
        for p in &mut self.people {
            p.step(self.cfg.dt_s, &self.true_map, grid, &robots);
        }
    }
    /// Adds a notification sink (operator console, pager, webhook bridge, ...).
    pub fn add_sink(&mut self, n: Box<dyn Notifier>) {
        self.sinks.push(n);
    }
    /// Puts an obstacle into the running world; the robots find it by themselves.
    pub fn add_hidden(&mut self, h: HiddenObstacle) {
        self.world.hidden.push(h);
        self.true_map = self.world.true_map();
        self.walkable = None;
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
        self.walkable = None;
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
        self.fields.1.clear();
        self.reassign = true;
        true
    }
    /// Adds a job for whichever robot gets it done soonest. Without
    /// [`MissionConfig::auto_assign`] it goes to the nearest robot in working order.
    pub fn add_job(&mut self, job: Vec2) {
        let near = (0..self.robots.len()).min_by(|a, b| {
            let d = |i: usize| {
                let r = &self.robots[i];
                (r.mode == Mode::Stranded, r.pose.pos().dist(job))
            };
            let (a, b) = (d(*a), d(*b));
            a.0.cmp(&b.0).then(a.1.total_cmp(&b.1))
        });
        if let Some(i) = near {
            self.add_goal(i, job);
        }
    }
    /// Appends a goal to a robot's mission while it runs. A robot already
    /// parked at a charger leaves once charged, one parked elsewhere at once.
    pub fn add_goal(&mut self, robot: usize, goal: Vec2) {
        let r = &mut self.robots[robot];
        if self.cfg.auto_assign {
            // into the pool, and on to the right robot
            r.goals.push(goal);
            r.outcome.push(None);
            self.reassign = true;
            self.share_jobs();
            self.pick_waiting_spots();
            return;
        }
        r.goals.push(goal);
        r.outcome.push(None);
        r.finished_goals = false;
        match r.mode {
            Mode::Done if r.charger.is_some() => r.mode = Mode::Charging,
            Mode::Done | Mode::Clearing => r.dispatch = true,
            Mode::Yielding | Mode::Recovering if r.resume_mode == Mode::Clearing => r.dispatch = true,
            _ => {}
        }
        self.pick_waiting_spots();
    }
    /// Advances every robot by one control period.
    pub fn step(&mut self) {
        self.share_jobs();
        self.t_s += self.cfg.dt_s;
        let first = self.log.len();
        let before: Vec<Vec2> = self.robots.iter().map(|r| r.pose.pos()).collect();
        for i in 0..self.robots.len() {
            let mut out = Vec::new();
            let others: Vec<Other> = self.robots.iter().filter(|r| r.id != i).map(Other::new).collect();
            self.robots[i].step(
                self.t_s,
                &self.world,
                &self.true_map,
                &others,
                &self.people,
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
        self.walk(&before);
        if self.cfg.auto_assign {
            self.take_over_jobs(first);
            self.share_jobs();
        }
    }

    fn notify(&mut self, robot: usize, kind: EventKind) {
        let e = Event {
            t_s: self.t_s,
            robot,
            kind,
        };
        for s in &mut self.sinks {
            s.notify(&e);
        }
        self.log.push(e);
    }

    /// Looks through the events from `first` on for reasons to assign again and
    /// for jobs a robot gave up on that another one can still try.
    fn take_over_jobs(&mut self, first: usize) {
        let mut given_up = Vec::new();
        for e in &self.log[first..] {
            match e.kind {
                EventKind::GoalReached { .. }
                | EventKind::ReturningToCharger { .. }
                | EventKind::WaitingForCharger { .. }
                | EventKind::Docked { .. }
                | EventKind::Resumed { .. }
                | EventKind::PathBlocked { .. }
                | EventKind::MissionComplete { .. }
                | EventKind::NeedsAssistance { .. } => self.reassign = true,
                EventKind::GoalSkipped { goal } => given_up.push((e.robot, goal)),
                _ => {}
            }
        }
        // from the back, so that the indices stay valid
        for (i, k) in given_up.into_iter().rev() {
            self.reassign = true;
            let job = self.robots[i].goals[k];
            self.refused.push((i, job));
            let other = self.robots.iter().any(|r| {
                r.mode != Mode::Stranded
                    && !self.refused.contains(&(r.id, job))
                    && r.plan(r.pose.pos(), job, &self.cfg).is_some()
            });
            if other {
                let r = &mut self.robots[i];
                r.goals.remove(k);
                r.outcome.remove(k);
                r.next_goal -= 1;
                r.goals.push(job);
                r.outcome.push(None);
                self.notify(i, EventKind::JobsHandedOver { jobs: 1 });
            }
        }
    }

    /// Spreads all jobs nobody is driving to over the robots.
    fn share_jobs(&mut self) {
        if !self.cfg.auto_assign || !std::mem::take(&mut self.reassign) {
            return;
        }
        let ids: Vec<usize> = (0..self.robots.len())
            .filter(|&i| self.robots[i].mode != Mode::Stranded)
            .collect();
        if ids.is_empty() {
            return;
        }
        let mut jobs: Vec<Vec2> = Vec::new();
        for i in 0..self.robots.len() {
            let r = &mut self.robots[i];
            let keep = r.committed();
            jobs.extend_from_slice(&r.goals[keep..]);
            let n = r.goals.len() - keep;
            if r.mode == Mode::Stranded && n > 0 {
                r.goals.truncate(keep);
                r.outcome.truncate(keep);
                self.notify(i, EventKind::JobsHandedOver { jobs: n });
            }
        }
        let between = self.travel_times(&jobs);
        let workers: Vec<Worker> = ids.iter().map(|&i| self.worker(&self.robots[i], &jobs)).collect();
        for (i, route) in ids.into_iter().zip(assign(&workers, &between)) {
            let goals = route.into_iter().map(|j| jobs[j]).collect();
            self.robots[i].set_open_goals(goals, &self.cfg);
        }
    }

    /// Driving times between jobs [s]; keeps the distance fields for the next call.
    fn travel_times(&mut self, jobs: &[Vec2]) -> Vec<Vec<f64>> {
        let seen = self.board.reports.len();
        if self.fields.0 != seen {
            self.fields = (seen, Vec::new());
        }
        self.fields.1.retain(|(p, _)| jobs.contains(p));
        if jobs.iter().any(|j| self.fields.1.iter().all(|(p, _)| p != j)) {
            let mut map = self.world.map.clone();
            map.obstacles.extend(self.board.reports.iter().map(|r| r.obstacle));
            let grid = OccupancyGrid::from_map(&map, self.cfg.grid_res_m, self.cfg.robot_radius_m);
            for j in jobs {
                if self.fields.1.iter().all(|(p, _)| p != j) {
                    let at = snap(&grid, *j, 0.3).unwrap_or(*j);
                    self.fields.1.push((*j, distance_field(&grid, &[at])));
                }
            }
        }
        jobs.iter()
            .map(|a| jobs.iter().map(|b| self.drive_time(*a, *b)).collect())
            .collect()
    }

    /// Driving time from `from` to `job`, whose distance field is known.
    fn drive_time(&self, from: Vec2, job: Vec2) -> f64 {
        const NO_WAY_S: f64 = 1e4;
        let Some((_, field)) = self.fields.1.iter().find(|(p, _)| *p == job) else {
            return NO_WAY_S;
        };
        let grid = &self.robots[0].grid;
        let mut d = field_at(grid, field, from);
        if !d.is_finite() {
            // inside the margin around an obstacle
            d = nearest_free(grid, from, 1.0).map_or(d, |q| field_at(grid, field, q) + q.dist(from));
        }
        if d.is_finite() {
            d / self.cfg.speed_mps
        } else {
            NO_WAY_S
        }
    }

    /// What `r` can offer: when and where it is free, and how far it gets then.
    fn worker(&self, r: &Robot, jobs: &[Vec2]) -> Worker {
        let cfg = &self.cfg;
        let v = cfg.speed_mps;
        // energy per second of driving, and what a full battery is good for
        let use_w = (cfg.battery.drive_wh_per_m * v * 3600.0 + cfg.battery.idle_w) * cfg.policy.safety_factor.max(1.0);
        let range = |wh: f64, home_m: f64| {
            let spare = wh - cfg.policy.required_wh(&cfg.battery, home_m);
            (spare * 3600.0 / use_w).max(0.0)
        };
        let left = r.remaining_m();
        let charging = !r.on_call() && matches!(r.task(), Mode::Returning | Mode::Queued | Mode::Charging | Mode::Done);
        let (at, ready_s, range_s) = if charging {
            let dock = r.charger.map_or(r.pose.pos(), |c| self.world.chargers[c].pos());
            let full = Battery::new(cfg.battery, cfg.policy.resume_soc);
            let wait = match r.task() {
                Mode::Queued => self.board.expected_wait_s(
                    r.id,
                    self.t_s,
                    Battery::new(cfg.battery, 0.2).time_to_soc_s(cfg.policy.resume_soc),
                ),
                _ => 0.0,
            };
            let drive = if r.path.is_empty() { 0.0 } else { left / v };
            let ready = drive + wait + r.battery.time_to_soc_s(cfg.policy.resume_soc);
            (dock, ready, range(full.charge_wh, 0.0))
        } else if r.committed() > r.next_goal {
            let g = r.goals[r.next_goal];
            let wh = r.battery.charge_wh - left * cfg.battery.drive_wh_per_m;
            (g, left / v, range(wh, r.dist_home(g, cfg)))
        } else {
            (r.pose.pos(), 0.0, range(r.battery.charge_wh, r.distance_home_m(cfg)))
        };
        let home = r.dist_home(at, cfg);
        Worker {
            ready_s,
            to_job_s: jobs.iter().map(|j| self.drive_time(at, *j)).collect(),
            range_s,
            charge_trip_s: if home.is_finite() { 2.0 * home / v } else { 0.0 },
            charge_ratio: use_w / cfg.battery.charge_w,
            refused: (0..jobs.len())
                .filter(|&j| self.refused.contains(&(r.id, jobs[j])))
                .collect(),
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
            waiting: Vec::new(),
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

    /// Three robots, one charger, everybody has to charge mid-mission.
    fn one_charger(queue: bool) -> Fleet {
        let mut w = world();
        w.chargers.truncate(1);
        let mut c = cfg();
        c.charger_queue = queue;
        c.battery = BatteryModel {
            capacity_wh: 80.0,
            drive_wh_per_m: 1.0,
            idle_w: 40.0,
            charge_w: 6000.0,
        };
        let mut f = Fleet::new(w, c);
        for (k, soc) in [0.60, 0.55, 0.65].into_iter().enumerate() {
            let y = 3.5 + 1.5 * k as f64;
            let goals = vec![Vec2::new(14.0, y), Vec2::new(5.0, y), Vec2::new(13.0, y + 1.0)];
            f.add_robot(Pose2::new(3.0, y, 0.0), goals, soc);
        }
        f
    }

    #[test]
    fn robots_take_turns_at_one_charger() {
        let mut f = one_charger(true);
        assert_eq!(f.world.waiting.len(), 3);
        let mut queued_together = 0;
        while f.t_s < 2000.0 && !f.all_finished() {
            f.step();
            queued_together = queued_together.max(f.board.queue.len());
            let docked = f.robots.iter().filter(|r| r.charger.is_some() && r.path.is_empty());
            assert!(docked.count() <= 1);
            for i in 0..3 {
                for j in 0..i {
                    assert!(f.robots[i].pose.pos().dist(f.robots[j].pose.pos()) >= 0.7);
                }
            }
        }
        let log: Vec<String> = f.log.iter().map(|e| e.message()).collect();
        assert!(
            f.robots.iter().all(|r| r.mode == Mode::Done && r.reached() == 3),
            "{log:#?}"
        );
        assert!(f.events("needs_assistance").is_empty(), "{log:#?}");
        assert!(queued_together >= 1 && !f.events("waiting_for_charger").is_empty());
        // finished robots cleared the dock and everyone ended up with a charge
        assert!(!f.events("charger_yielded").is_empty(), "{log:#?}");
        assert!(f.robots.iter().all(|r| r.battery.soc() > 0.5));
        assert!(f.board.queue.is_empty());
        // a robot parked away from the charger still takes a new job
        let away = f.robots.iter().find(|r| r.charger.is_none()).unwrap().id;
        f.add_goal(away, Vec2::new(5.0, 3.0));
        assert!(f.run(4000.0));
        assert_eq!(f.robots[away].reached(), 4);
    }

    #[test]
    fn without_the_queue_a_taken_charger_strands_robots() {
        let mut f = one_charger(false);
        assert!(f.run(2000.0));
        assert!(f.robots.iter().any(|r| r.mode == Mode::Stranded));
    }

    #[test]
    fn the_emptiest_robot_charges_first() {
        let mut f = one_charger(true);
        // robot 0 is charging; 1 and 2 wait, 2 with less in the battery
        f.robots[0].goals.clear();
        f.robots[0].outcome.clear();
        f.robots[0].battery.charge_wh = 20.0;
        for (i, wh) in [(1, 25.0), (2, 22.0)] {
            f.robots[i].battery.charge_wh = wh;
        }
        f.run(300.0);
        let docked: Vec<usize> = f.events("docked").iter().map(|e| e.robot).collect();
        assert_eq!(docked[..3], [0, 2, 1], "{docked:?}");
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
    fn an_idle_robot_lets_an_urgent_one_charge_first() {
        let mut f = one_charger(true);
        f.robots.truncate(2);
        // robot 0 has nothing to do and docks first; robot 1 still has to work
        f.robots[0].goals.clear();
        f.robots[0].outcome.clear();
        f.robots[0].battery.charge_wh = 40.0;
        f.robots[1].battery.charge_wh = 24.0;
        assert!(f.run(600.0));
        let of = |k: &str| -> Vec<usize> { f.events(k).iter().map(|e| e.robot).collect() };
        assert_eq!(of("docked")[..3], [0, 1, 0], "{:?}", of("docked"));
        assert_eq!(of("charger_yielded")[0], 0);
        assert!(f.robots.iter().all(|r| r.mode == Mode::Done));
        assert_eq!(f.robots[1].reached(), 3);
    }

    /// Two rooms joined by one 6 m long, 1.2 m wide corridor.
    fn corridor(pull_over: bool, robots: usize) -> Fleet {
        let w = World {
            map: Map2D::new(Vec2::new(0.0, 0.0), Vec2::new(20.0, 10.0))
                .rect(7.0, 0.0, 13.0, 4.4)
                .rect(7.0, 5.6, 13.0, 10.0),
            hidden: Vec::new(),
            chargers: vec![
                Pose2::new(0.5, 2.0, PI),
                Pose2::new(0.5, 8.0, PI),
                Pose2::new(19.5, 2.0, 0.0),
                Pose2::new(19.5, 8.0, 0.0),
            ],
            waiting: Vec::new(),
        };
        let mut c = cfg();
        c.pull_over = pull_over;
        let mut f = Fleet::new(w, c);
        for k in 0..robots {
            let y = 2.5 + 1.7 * (k / 2) as f64;
            let (a, b) = (Vec2::new(4.0, y), Vec2::new(16.0, y));
            let (from, to) = if k % 2 == 0 { (a, b) } else { (b, a) };
            f.add_robot(Pose2::new(from.x, from.y, 0.0), vec![to, from, to], 1.0);
        }
        f
    }

    #[test]
    fn robots_pass_each_other_in_a_one_lane_corridor() {
        for robots in [2, 4] {
            let mut f = corridor(true, robots);
            while f.t_s < 1500.0 && !f.all_finished() {
                f.step();
                for i in 0..robots {
                    for j in 0..i {
                        assert!(f.robots[i].pose.pos().dist(f.robots[j].pose.pos()) >= 0.7);
                    }
                }
            }
            let log: Vec<String> = f.log.iter().map(|e| e.message()).collect();
            assert!(
                f.robots.iter().all(|r| r.mode == Mode::Done && r.reached() == 3),
                "{robots} robots, t {}: {log:#?}",
                f.t_s
            );
            assert!(!f.events("pulling_over").is_empty());
        }
        // without it they stand nose to nose and an operator has to come
        let mut f = corridor(false, 2);
        assert!(!f.run(600.0));
        assert!(!f.events("needs_assistance").is_empty());
    }

    /// Three robots in the hall, all jobs on the list of robot 0.
    fn uneven(auto_assign: bool) -> Fleet {
        let mut c = cfg();
        c.auto_assign = auto_assign;
        let mut f = Fleet::new(world(), c);
        let jobs = vec![
            Vec2::new(14.0, 2.0),
            Vec2::new(5.0, 9.0),
            Vec2::new(14.0, 9.0),
            Vec2::new(5.0, 4.0),
            Vec2::new(10.0, 9.0),
            Vec2::new(10.0, 4.0),
        ];
        f.add_robot(Pose2::new(3.0, 3.2, 0.0), jobs, 1.0);
        f.add_robot(Pose2::new(3.0, 5.0, 0.0), Vec::new(), 1.0);
        f.add_robot(Pose2::new(3.0, 8.0, 0.0), Vec::new(), 1.0);
        f
    }
    fn jobs_done(f: &Fleet) -> usize {
        f.robots.iter().map(|r| r.reached()).sum()
    }

    #[test]
    fn robots_do_not_touch_people() {
        let run = |minds: bool, seed: u64| {
            let mut f = crate::scenes::ops_demo();
            f.cfg.people.enabled = minds;
            f.add_people(6, seed);
            assert!(f.run(1500.0), "seed {seed}");
            assert_eq!(jobs_done(&f), 8, "seed {seed}");
            assert_eq!(f.events("touched_person").len(), f.contacts);
            (f.contacts, f.closest_person_m)
        };
        let mut careless = 0;
        for seed in 0..4 {
            let (contacts, closest) = run(true, seed);
            assert!(contacts == 0 && closest > 0.2, "seed {seed}: {contacts} {closest}");
            careless += run(false, seed).0;
        }
        assert!(careless > 0);
    }

    #[test]
    fn somebody_standing_in_the_way() {
        // in the middle of a wide room: around them; in the only door: wait and call
        let go = |map: Map2D, stands: Vec2| {
            let w = World {
                map,
                hidden: Vec::new(),
                chargers: vec![Pose2::new(0.5, 2.0, PI)],
                waiting: Vec::new(),
            };
            let mut f = Fleet::new(w, cfg());
            f.add_robot(Pose2::new(2.0, 3.0, 0.0), vec![Vec2::new(10.0, 3.0)], 1.0);
            f.add_person(vec![stands], 1.0);
            f.run(150.0);
            assert_eq!(f.contacts, 0);
            f
        };
        let room = Map2D::new(Vec2::new(0.0, 0.0), Vec2::new(12.0, 6.0));
        let f = go(room.clone(), Vec2::new(6.0, 3.0));
        assert!(f.all_finished() && f.t_s < 60.0 && jobs_done(&f) == 1);
        let door = room.rect(5.8, 0.0, 6.2, 2.4).rect(5.8, 3.6, 6.2, 6.0);
        let f = go(door, Vec2::new(6.0, 3.0));
        assert_eq!((jobs_done(&f), f.events("needs_assistance").len()), (0, 1));
    }

    #[test]
    fn a_job_under_a_parked_robot_is_given_up() {
        let mut f = Fleet::new(world(), cfg());
        f.add_robot(Pose2::new(2.0, 5.0, 0.0), vec![Vec2::new(3.0, 5.0)], 1.0);
        f.add_robot(
            Pose2::new(12.0, 5.0, 0.0),
            vec![Vec2::new(12.0, 6.0), Vec2::new(0.8, 5.0), Vec2::new(5.0, 9.0)],
            1.0,
        );
        assert!(f.run(900.0));
        assert_eq!((f.robots[1].reached(), f.robots[1].skipped()), (2, 1));
    }

    #[test]
    fn charges_enough_for_a_far_job() {
        // half a battery is not enough: it must not set out and turn back
        let mut c = cfg();
        c.auto_assign = true;
        c.battery.capacity_wh = 60.0;
        c.battery.drive_wh_per_m = 1.0;
        let mut f = Fleet::new(world(), c);
        f.add_robot(Pose2::new(2.0, 5.0, 0.0), Vec::new(), 0.3);
        f.run(5.0);
        f.add_job(Vec2::new(14.0, 8.0));
        assert!(f.run(900.0));
        assert_eq!(jobs_done(&f), 1);
        assert_eq!(f.events("charged").len(), 1);
    }

    #[test]
    fn shared_jobs_finish_sooner() {
        let (mut own, mut shared) = (uneven(false), uneven(true));
        assert!(own.run(900.0) && shared.run(900.0));
        assert_eq!((jobs_done(&own), jobs_done(&shared)), (6, 6));
        // the time that counts is that of the last job; then they queue for two chargers
        let last = |f: &Fleet| f.events("goal_reached").last().unwrap().t_s;
        assert!(last(&shared) < 0.7 * last(&own), "{} vs {}", last(&shared), last(&own));
        // a late job goes to a robot already parked, and still gets done
        shared.add_job(Vec2::new(12.0, 5.5));
        assert!(!shared.all_finished());
        assert!(shared.run(1800.0));
        assert_eq!(jobs_done(&shared), 7);
    }

    #[test]
    fn the_others_take_over_from_a_stranded_robot() {
        let mut f = uneven(true);
        f.run(3.0);
        let lost = (0..3).max_by_key(|&i| f.robots[i].goals.len()).unwrap();
        assert!(f.robots[lost].goals.len() >= 2);
        f.robots[lost].battery.charge_wh = 0.0;
        assert!(f.run(900.0));
        assert_eq!(f.robots[lost].mode, Mode::Stranded);
        assert_eq!(jobs_done(&f), 6);
        assert_eq!(f.events("jobs_handed_over").len(), 1);
        // nobody left: the jobs stay open and the run still ends
        let mut f = uneven(true);
        f.run(3.0);
        for r in &mut f.robots {
            r.battery.charge_wh = 0.0;
        }
        assert!(f.run(900.0));
        assert!(jobs_done(&f) < 6);
    }

    #[test]
    fn many_robots_share_one_charger() {
        // 40 missions with random jobs, spread over threads
        std::thread::scope(|sc| {
            for seed in 0..8 {
                sc.spawn(move || (0..5).for_each(|round| shared_charger(100 + 5 * seed + round, seed % 2 == 1)));
            }
        });
    }

    fn shared_charger(seed: u64, auto_assign: bool) {
        let mut rng = crate::rng::Rng::new(seed);
        let mut w = crate::scenes::ops_floor();
        w.chargers.truncate(1);
        w.hidden.clear();
        let mut c = crate::scenes::ops_demo().cfg;
        c.battery.idle_w = 40.0;
        c.auto_assign = auto_assign;
        let map = w.map.clone();
        let mut f = Fleet::new(w, c);
        for k in 0..4 {
            let mut goals = Vec::new();
            while goals.len() < 4 {
                let g = Vec2::new(rng.range(0.5, 19.5), rng.range(0.5, 11.5));
                if map.is_free(g, 0.5) {
                    goals.push(g);
                }
            }
            let start = Pose2::new(4.6, 1.5 + 2.4 * k as f64, 0.0);
            f.add_robot(start, goals, rng.range(0.4, 1.0));
        }
        while f.t_s < 3000.0 && !f.all_finished() {
            f.step();
            for i in 0..4 {
                for j in 0..i {
                    let gap = f.robots[i].pose.pos().dist(f.robots[j].pose.pos());
                    assert!(gap >= 0.7, "seed {seed}, t {:.1}: gap {gap}", f.t_s);
                }
            }
        }
        let bad: Vec<String> = f
            .robots
            .iter()
            .filter(|r| r.mode != Mode::Done || (!auto_assign && r.reached() != 4))
            .map(|r| {
                format!(
                    "{} {:?} at {:?} reached {} soc {:.2}",
                    r.id,
                    r.mode,
                    r.pose,
                    r.reached(),
                    r.battery.soc()
                )
            })
            .collect();
        let tail: Vec<String> = f.log.iter().rev().take(8).map(|e| e.message()).collect();
        assert_eq!(jobs_done(&f), 16);
        assert!(bad.is_empty(), "seed {seed}, t {:.0}: {bad:#?} {tail:#?}", f.t_s);
    }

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
            f.cfg.auto_assign = round % 2 == 1;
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
