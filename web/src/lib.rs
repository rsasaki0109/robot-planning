//! WebAssembly bindings for the browser playground in `web/www`.
//!
//! Plain `extern "C"` functions with numeric arguments, no wasm-bindgen: the
//! page edits one shared [`Map2D`], writes list inputs into the input buffer
//! (`input`), calls a planner or a simulation step, then reads the result from
//! numbered `f64` output buffers (`buf_ptr` / `buf_len`).

use robo_planning::arm::{ArmSpace, PlanarArm};
use robo_planning::arm3d::{self, Arm3, Arm3Space, Controller, Obstacle3, SimConfig, V3};
use robo_planning::battery::{BatteryModel, ReturnPolicy};
use robo_planning::dwa::{self, DwaConfig, MovingDisc};
use robo_planning::geometry::path_length;
use robo_planning::grid::{self, OccupancyGrid};
use robo_planning::hybrid_astar::{self, HybridAStarConfig};
use robo_planning::mission::{Fleet, HiddenObstacle, MissionConfig, Mode, World};
use robo_planning::multi_robot::{prioritized_plan, Agent, RvoConfig, RvoSim};
use robo_planning::recovery::{RecoveryAction, RecoveryLadder};
use robo_planning::rng::Rng;
use robo_planning::sampling::{self, Point2Space, SamplingConfig, SamplingResult, StateSpace, Tree};
use robo_planning::trajectory::JointTrajectory;
use robo_planning::{coverage, dubins, reeds_shepp, tour, Map2D, Obstacle, Pose2, Vec2};
use std::cell::RefCell;

const NBUF: usize = 6;

/// One DWA robot. Several can drive the same course at once (one per method);
/// they share the walking people but do not see each other.
struct Dwa {
    pose: Pose2,
    v: f64,
    w: f64,
    goal: Vec2,
    /// follow a global A* path (true) or head straight for the goal
    use_global: bool,
    trail: Vec<Vec2>,
    rollout: Vec<Vec2>,
    target: Vec2,
    status: u32,
    /// global A* path the local planner follows (empty: drive straight at the goal)
    global: Vec<Vec2>,
    progress: usize,
    global_failed: bool,
}

struct State {
    map: Map2D,
    input: Vec<f64>,
    bufs: [Vec<f64>; NBUF],
    dwa: Vec<Dwa>,
    movers: Vec<MovingDisc>,
    crowd: Option<RvoSim>,
    arm: Option<PlanarArm>,
    arm3: Arm3,
    obs3: Vec<Obstacle3>,
    /// unattended fleets, one per operating policy
    ops: Vec<Fleet>,
    text: String,
}

thread_local! {
    static S: RefCell<State> = RefCell::new(State {
        map: Map2D::new(Vec2::new(0.0, 0.0), Vec2::new(20.0, 12.0)),
        input: Vec::new(),
        bufs: Default::default(),
        dwa: Vec::new(),
        movers: Vec::new(),
        crowd: None,
        arm: None,
        arm3: Arm3::six_axis(),
        obs3: Vec::new(),
        ops: Vec::new(),
        text: String::new(),
    });
}

fn with<R>(f: impl FnOnce(&mut State) -> R) -> R {
    S.with(|s| f(&mut s.borrow_mut()))
}

fn clear_bufs(s: &mut State) {
    for b in s.bufs.iter_mut() {
        b.clear();
    }
}

fn push_pts(b: &mut Vec<f64>, pts: &[Vec2]) {
    for p in pts {
        b.extend_from_slice(&[p.x, p.y]);
    }
}

fn input_pts(s: &State, n: usize, stride: usize, off: usize) -> Vec<Vec2> {
    (0..n)
        .map_while(|i| {
            let k = i * stride + off;
            Some(Vec2::new(*s.input.get(k)?, *s.input.get(k + 1)?))
        })
        .collect()
}

/// Pointer to output buffer `i`.
#[no_mangle]
pub extern "C" fn buf_ptr(i: u32) -> *const f64 {
    with(|s| s.bufs[i as usize % NBUF].as_ptr())
}

/// Length (in f64) of output buffer `i`.
#[no_mangle]
pub extern "C" fn buf_len(i: u32) -> u32 {
    with(|s| s.bufs[i as usize % NBUF].len() as u32)
}

/// Resizes the input buffer to `n` zeros and returns where the page writes it.
#[no_mangle]
pub extern "C" fn input(n: u32) -> *mut f64 {
    with(|s| {
        s.input = vec![0.0; n as usize];
        s.input.as_mut_ptr()
    })
}

// ---------------------------------------------------------------- map

/// Empties the map and sets its bounds.
#[no_mangle]
pub extern "C" fn map_reset(x0: f64, y0: f64, x1: f64, y1: f64) {
    with(|s| {
        s.map = Map2D::new(Vec2::new(x0, y0), Vec2::new(x1, y1));
        sync_crowd(s);
    })
}

/// Adds an axis-aligned rectangle.
#[no_mangle]
pub extern "C" fn map_add_rect(x0: f64, y0: f64, x1: f64, y1: f64) {
    with(|s| {
        s.map = std::mem::replace(&mut s.map, Map2D::new(Vec2::default(), Vec2::default())).rect(x0, y0, x1, y1);
        sync_crowd(s);
    })
}

/// Adds a disc.
#[no_mangle]
pub extern "C" fn map_add_circle(x: f64, y: f64, r: f64) {
    with(|s| {
        s.map = std::mem::replace(&mut s.map, Map2D::new(Vec2::default(), Vec2::default())).circle(x, y, r);
        sync_crowd(s);
    })
}

/// Removes the obstacle under a point (the last one added first); returns whether one was removed.
#[no_mangle]
pub extern "C" fn map_remove_at(x: f64, y: f64) -> u32 {
    with(|s| {
        let p = Vec2::new(x, y);
        let hit = s.map.obstacles.iter().rposition(|o| o.distance(p) <= 0.0);
        if let Some(i) = hit {
            s.map.obstacles.remove(i);
            sync_crowd(s);
        }
        hit.is_some() as u32
    })
}

fn sync_crowd(s: &mut State) {
    if let Some(c) = s.crowd.as_mut() {
        c.map = s.map.clone();
    }
}

/// Writes the obstacles to buffer 0 as `[kind, a, b, c, d]` records
/// (kind 0 = rect `x0 y0 x1 y1`, kind 1 = circle `x y r 0`).
#[no_mangle]
pub extern "C" fn map_obstacles() {
    with(|s| {
        clear_bufs(s);
        for o in &s.map.obstacles {
            let rec = match *o {
                Obstacle::Rect { min, max } => [0.0, min.x, min.y, max.x, max.y],
                Obstacle::Circle { center, radius_m } => [1.0, center.x, center.y, radius_m, 0.0],
            };
            s.bufs[0].extend_from_slice(&rec);
        }
    })
}

/// Whether a disc of `margin` radius at `(x, y)` is collision-free.
#[no_mangle]
pub extern "C" fn map_is_free(x: f64, y: f64, margin: f64) -> u32 {
    with(|s| s.map.is_free(Vec2::new(x, y), margin) as u32)
}

// ---------------------------------------------------------------- point robot

fn push_trees<S: Clone>(b: &mut Vec<f64>, trees: &[Tree<S>], xy: impl Fn(&S) -> Vec2, max_edges: usize) -> usize {
    let mut nodes = 0;
    let total: usize = trees.iter().map(|t| t.nodes.len()).sum();
    let every = total.div_ceil(max_edges.max(1)).max(1);
    for t in trees {
        nodes += t.nodes.len();
        for (k, (a, c)) in t.edges().into_iter().enumerate() {
            if k % every == 0 {
                let (p, q) = (xy(&a), xy(&c));
                b.extend_from_slice(&[p.x, p.y, q.x, q.y]);
            }
        }
    }
    nodes
}

/// Plans for a disc robot of radius `margin`.
///
/// `algo`: 0 Dijkstra, 1 A*, 2 weighted A* (weight `w`), 3 greedy best-first,
/// 4 Theta* (any-angle), 5 RRT, 6 RRT*, 7 RRT-Connect, 8 PRM.
/// `res` is the grid cell [m] (0-4), `iters` the iteration budget (5-8).
///
/// Buffers: 0 path `x y`, 1 explored cells `x y` (grid), 2 tree edges `x0 y0 x1 y1`
/// (sampling), 3 stats `[cost, expanded_or_iterations, nodes, post_cost]`,
/// 4 post-processed path (line-of-sight pruned or shortcut-smoothed).
/// Returns 1 when a path was found.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn plan_point(
    algo: u32,
    sx: f64,
    sy: f64,
    gx: f64,
    gy: f64,
    margin: f64,
    res: f64,
    iters: u32,
    seed: u32,
    w: f64,
) -> u32 {
    with(|s| {
        clear_bufs(s);
        let (start, goal) = (Vec2::new(sx, sy), Vec2::new(gx, gy));
        let map = &s.map;
        match algo {
            0..=4 => {
                let g = OccupancyGrid::from_map(map, res.clamp(0.05, 1.0), margin);
                let r = match algo {
                    0 => grid::dijkstra(&g, start, goal),
                    1 => grid::astar(&g, start, goal),
                    2 => grid::search(&g, start, goal, w.max(1.0)),
                    3 => grid::search(&g, start, goal, 1000.0),
                    _ => grid::theta_star(&g, start, goal),
                };
                let Some(r) = r else { return 0 };
                push_pts(&mut s.bufs[0], &r.points);
                push_pts(&mut s.bufs[1], &r.expanded_cells);
                let pruned = grid::prune_line_of_sight(map, &r.points, margin);
                s.bufs[3].extend_from_slice(&[r.cost_m, r.expanded as f64, r.expanded as f64, path_length(&pruned)]);
                push_pts(&mut s.bufs[4], &pruned);
                1
            }
            5..=8 => {
                let sp = Point2Space { map, margin_m: margin };
                let span = (map.max.x - map.min.x).max(map.max.y - map.min.y);
                let cfg = SamplingConfig {
                    step: span / 30.0,
                    goal_bias: 0.05,
                    max_iters: (iters as usize).clamp(10, 50_000),
                    goal_tolerance: span / 60.0,
                    seed: seed as u64,
                };
                let r = match algo {
                    5 => sampling::rrt(&sp, &start, &goal, &cfg),
                    6 => sampling::rrt_star(&sp, &start, &goal, &cfg, span / 10.0),
                    7 => sampling::rrt_connect(&sp, &start, &goal, &cfg),
                    // roadmap size: a fifth of the budget keeps PRM interactive
                    _ => sampling::prm(
                        &sp,
                        &start,
                        &goal,
                        (cfg.max_iters / 5).clamp(50, 1200),
                        span / 10.0,
                        seed as u64,
                    ),
                };
                let mut nodes = push_trees(&mut s.bufs[2], &r.trees, |p| *p, 20_000);
                if algo == 8 {
                    nodes = (cfg.max_iters / 5).clamp(50, 1200);
                }
                if !r.found() {
                    s.bufs[3].extend_from_slice(&[0.0, r.iterations as f64, nodes as f64, 0.0]);
                    return 0;
                }
                push_pts(&mut s.bufs[0], &r.path);
                let sc = sampling::shortcut(&sp, &r.path, 300, seed as u64 + 1);
                s.bufs[3].extend_from_slice(&[
                    r.cost,
                    r.iterations as f64,
                    nodes as f64,
                    sampling::path_cost(&sp, &sc),
                ]);
                push_pts(&mut s.bufs[4], &sc);
                1
            }
            _ => 0,
        }
    })
}

// ---------------------------------------------------------------- car

fn car_cfg(turn_r: f64, reverse: bool, xy_res: f64) -> HybridAStarConfig {
    HybridAStarConfig {
        min_turn_radius_m: turn_r,
        footprint_radius_m: 0.95,
        footprint_front_offset_m: 2.0,
        allow_reverse: reverse,
        xy_resolution_m: xy_res,
        max_expansions: 60_000,
        ..Default::default()
    }
}

/// Whether the car footprint (two discs, r = 0.95 m, 2 m apart) is free at a rear-axle pose.
#[no_mangle]
pub extern "C" fn car_free(x: f64, y: f64, th: f64) -> u32 {
    with(|s| hybrid_astar::car_free(&s.map, &car_cfg(4.0, false, 0.5), Pose2::new(x, y, th)) as u32)
}

/// Car planning. `method`: 0 Hybrid A* forward only, 1 Hybrid A* with reversing,
/// 2 Dubins curve, 3 Reeds-Shepp curve (2 and 3 ignore obstacles).
///
/// Buffers: 0 poses `x y theta dir`, 1 explored primitive ends `x y` (Hybrid A*),
/// 2 poses in collision `x y theta` (curves), 3 stats `[length, expanded, cusps, collisions]`.
/// Returns 1 when a path was found.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn plan_car(
    method: u32,
    sx: f64,
    sy: f64,
    sth: f64,
    gx: f64,
    gy: f64,
    gth: f64,
    turn_r: f64,
    xy_res: f64,
) -> u32 {
    with(|s| {
        clear_bufs(s);
        let (start, goal) = (Pose2::new(sx, sy, sth), Pose2::new(gx, gy, gth));
        let r_turn = turn_r.clamp(1.0, 20.0);
        let cfg = car_cfg(r_turn, method == 1, xy_res.clamp(0.2, 2.0));
        let (poses, dirs, expanded): (Vec<Pose2>, Vec<f64>, usize) = match method {
            0 | 1 => {
                let Some(r) = hybrid_astar::plan(&s.map, start, goal, &cfg) else {
                    return 0;
                };
                push_pts(&mut s.bufs[1], &r.explored);
                (r.poses, r.directions, r.expanded)
            }
            2 => {
                let Some(p) = dubins::shortest(start, goal, r_turn) else {
                    return 0;
                };
                let ps = p.sample_many(0.2);
                let d = vec![1.0; ps.len()];
                (ps, d, 0)
            }
            _ => {
                let Some(p) = reeds_shepp::shortest(start, goal, r_turn) else {
                    return 0;
                };
                let (ps, d) = p.sample_many(0.2).into_iter().unzip();
                (ps, d, 0)
            }
        };
        let mut len = 0.0;
        let mut hits = 0;
        for (i, (p, d)) in poses.iter().zip(&dirs).enumerate() {
            s.bufs[0].extend_from_slice(&[p.x, p.y, p.theta_rad, *d]);
            if i > 0 {
                len += p.pos().dist(poses[i - 1].pos());
            }
            if !hybrid_astar::car_free(&s.map, &cfg, *p) {
                hits += 1;
                s.bufs[2].extend_from_slice(&[p.x, p.y, p.theta_rad]);
            }
        }
        let cusps = dirs.windows(2).filter(|w| w[0] != w[1]).count();
        s.bufs[3].extend_from_slice(&[len, expanded as f64, cusps as f64, hits as f64]);
        1
    })
}

// ---------------------------------------------------------------- DWA

fn dwa_cfg() -> DwaConfig {
    DwaConfig {
        v_max_mps: 1.4,
        w_max_radps: 2.0,
        a_max_mps2: 1.5,
        alpha_max_radps2: 4.0,
        ..Default::default()
    }
}

/// Removes every DWA robot (the people stay).
#[no_mangle]
pub extern "C" fn dwa_clear_robots() {
    with(|s| s.dwa.clear())
}

/// Adds a DWA robot at `(x, y, th)`; `global` != 0 makes it follow an A* path to
/// its goal (A* global + DWA local), otherwise it heads straight for the goal.
/// Returns the robot index.
#[no_mangle]
pub extern "C" fn dwa_add_robot(x: f64, y: f64, th: f64, global: u32) -> u32 {
    with(|s| {
        s.dwa.push(Dwa {
            pose: Pose2::new(x, y, th),
            v: 0.0,
            w: 0.0,
            goal: Vec2::new(x, y),
            use_global: global != 0,
            trail: vec![Vec2::new(x, y)],
            rollout: Vec::new(),
            target: Vec2::new(x, y),
            status: 1,
            global: Vec::new(),
            progress: 0,
            global_failed: false,
        });
        (s.dwa.len() - 1) as u32
    })
}

/// Sets the goal of every DWA robot; robots following a global path plan it now.
/// `keep_trail` != 0 keeps the driven trails (used when replanning after a map edit).
#[no_mangle]
pub extern "C" fn dwa_set_goal(x: f64, y: f64, keep_trail: u32) {
    with(|s| {
        let State { map, dwa, .. } = s;
        let r = dwa_cfg().robot_radius_m;
        let g = dwa
            .iter()
            .any(|d| d.use_global)
            .then(|| OccupancyGrid::from_map(map, 0.1, r + 0.05));
        for d in dwa.iter_mut() {
            d.goal = Vec2::new(x, y);
            d.status = 0;
            if keep_trail == 0 {
                d.trail.clear();
                d.trail.push(d.pose.pos());
            }
            d.global.clear();
            d.progress = 0;
            d.global_failed = false;
            if let (true, Some(g)) = (d.use_global, g.as_ref()) {
                match grid::astar(g, d.pose.pos(), d.goal) {
                    Some(p) => d.global = grid::prune_line_of_sight(map, &p.points, r + 0.1),
                    None => d.global_failed = true,
                }
            }
        }
    })
}

/// Adds a walking person (disc moving at constant velocity, bouncing off walls).
#[no_mangle]
pub extern "C" fn dwa_add_mover(x: f64, y: f64, vx: f64, vy: f64, r: f64) {
    with(|s| {
        s.movers.push(MovingDisc {
            pos: Vec2::new(x, y),
            vel: Vec2::new(vx, vy),
            radius_m: r,
        })
    })
}

/// Removes all walking people.
#[no_mangle]
pub extern "C" fn dwa_clear_movers() {
    with(|s| s.movers.clear())
}

/// Pure-pursuit carrot on the global path: the first point at least `look`
/// metres from the robot, searched forward from the robot's projection on the
/// current segment.
fn carrot(d: &mut Dwa, look: f64) -> Vec2 {
    let n = d.global.len();
    if n < 2 {
        return d.goal;
    }
    let p = d.pose.pos();
    let proj = |a: Vec2, b: Vec2| {
        let ab = b - a;
        let l2 = ab.dot(ab);
        if l2 < 1e-12 {
            1.0
        } else {
            ((p - a).dot(ab) / l2).clamp(0.0, 1.0)
        }
    };
    // segment k runs from global[k] to global[k + 1]; move on once past its end
    while d.progress + 2 < n && proj(d.global[d.progress], d.global[d.progress + 1]) >= 1.0 {
        d.progress += 1;
    }
    for k in d.progress..n - 1 {
        let (a, b) = (d.global[k], d.global[k + 1]);
        let t0 = if k == d.progress { proj(a, b) } else { 0.0 };
        let steps = ((a.dist(b) * (1.0 - t0)) / 0.05).ceil().max(1.0) as usize;
        for i in 0..=steps {
            let q = a.lerp(b, t0 + (1.0 - t0) * i as f64 / steps as f64);
            if q.dist(p) >= look {
                return q;
            }
        }
    }
    d.goal
}

/// One 0.1 s control step: every DWA robot picks and applies a command, then the people move.
#[no_mangle]
pub extern "C" fn dwa_step() {
    with(|s| {
        let State { map, dwa, movers, .. } = s;
        let cfg = dwa_cfg();
        for d in dwa.iter_mut() {
            let target = carrot(d, 1.5);
            d.target = target;
            d.rollout.clear();
            if d.pose.pos().dist(d.goal) < 0.25 {
                d.v = 0.0;
                d.w = 0.0;
                d.status = 1;
                continue;
            }
            d.status = if d.global_failed { 3 } else { 0 };
            match dwa::plan_with_movers(map, movers, d.pose, d.v, d.w, target, &cfg) {
                Some(cmd) => {
                    d.v = cmd.v_mps;
                    d.w = cmd.w_radps;
                    d.rollout = cmd.rollout.iter().map(|p| p.pos()).collect();
                }
                None => {
                    d.v = 0.0;
                    d.w = 0.0;
                    d.status = 2;
                }
            }
            let p = dwa::rollout(d.pose, d.v, d.w, cfg.dt_s, 1)[1];
            d.pose = p;
            if d.trail.last().is_none_or(|q| q.dist(p.pos()) > 0.05) {
                d.trail.push(p.pos());
                if d.trail.len() > 4000 {
                    d.trail.drain(..1000);
                }
            }
        }
        // people walk and bounce off walls and obstacles
        for m in movers.iter_mut() {
            let next = m.pos + m.vel * cfg.dt_s;
            if map.is_free(next, m.radius_m) {
                m.pos = next;
            } else {
                let nx = Vec2::new(m.pos.x + m.vel.x * cfg.dt_s, m.pos.y);
                let ny = Vec2::new(m.pos.x, m.pos.y + m.vel.y * cfg.dt_s);
                let (fx, fy) = (map.is_free(nx, m.radius_m), map.is_free(ny, m.radius_m));
                if !fx {
                    m.vel.x = -m.vel.x;
                }
                if !fy {
                    m.vel.y = -m.vel.y;
                }
                if fx == fy {
                    m.vel = m.vel * -1.0;
                }
            }
        }
    })
}

/// State of DWA robot `i`. Buffers: 0 `[x, y, theta, v, w, goal_x, goal_y, clearance,
/// carrot_x, carrot_y]`, 1 predicted rollout `x y`, 3 trail `x y`, 4 global path `x y`.
/// Returns 0 driving, 1 arrived (or idle), 2 no admissible command, 3 no global path
/// (driving straight), 9 no such robot.
#[no_mangle]
pub extern "C" fn dwa_get(i: u32) -> u32 {
    with(|s| {
        clear_bufs(s);
        let State {
            map, bufs, dwa, movers, ..
        } = s;
        let Some(d) = dwa.get(i as usize) else { return 9 };
        let clearance = movers
            .iter()
            .map(|m| d.pose.pos().dist(m.pos) - m.radius_m)
            .fold(map.clearance(d.pose.pos()), f64::min)
            - dwa_cfg().robot_radius_m;
        bufs[0].extend_from_slice(&[
            d.pose.x,
            d.pose.y,
            d.pose.theta_rad,
            d.v,
            d.w,
            d.goal.x,
            d.goal.y,
            clearance,
            d.target.x,
            d.target.y,
        ]);
        push_pts(&mut bufs[1], &d.rollout);
        push_pts(&mut bufs[3], &d.trail);
        push_pts(&mut bufs[4], &d.global);
        d.status
    })
}

/// Walking people. Buffer 2: `x y r` per person.
#[no_mangle]
pub extern "C" fn dwa_people() {
    with(|s| {
        s.bufs[2].clear();
        for m in &s.movers {
            s.bufs[2].extend_from_slice(&[m.pos.x, m.pos.y, m.radius_m]);
        }
    })
}

// ---------------------------------------------------------------- multi-robot

const ROBOT_R: f64 = 0.3;

/// Start and goal positions for `n` robots. `scenario` 0: antipodal swap on a
/// circle, 1: two groups crossing, 2: random (`seed`), 3: left column to right
/// column in reversed order. Buffer 0: `sx sy gx gy` per robot.
#[no_mangle]
pub extern "C" fn crowd_scenario(n: u32, scenario: u32, seed: u32) {
    with(|s| {
        clear_bufs(s);
        let map = &s.map;
        let c = (map.min + map.max) * 0.5;
        let half = Vec2::new((map.max.x - map.min.x) * 0.5, (map.max.y - map.min.y) * 0.5);
        let rad = half.x.min(half.y) - 0.8;
        let n = n.clamp(2, 60) as usize;
        let mut rng = Rng::new(seed as u64);
        let mut starts: Vec<Vec2> = Vec::new();
        let mut goals: Vec<Vec2> = Vec::new();
        let pick = |taken: &[Vec2], rng: &mut Rng| {
            for _ in 0..800 {
                let p = Vec2::new(
                    rng.range(map.min.x + 0.6, map.max.x - 0.6),
                    rng.range(map.min.y + 0.6, map.max.y - 0.6),
                );
                if map.is_free(p, ROBOT_R + 0.1) && taken.iter().all(|q| q.dist(p) > 2.0 * ROBOT_R + 0.35) {
                    return p;
                }
            }
            c
        };
        for i in 0..n {
            let (p, g) = match scenario {
                0 => {
                    let th = 2.0 * std::f64::consts::PI * i as f64 / n as f64;
                    let p = c + Vec2::new(th.cos(), th.sin()) * rad;
                    (p, c * 2.0 - p)
                }
                1 | 3 => {
                    let rows = if scenario == 1 { n.div_ceil(2) } else { n };
                    let k = if scenario == 1 { i / 2 } else { i };
                    let gap = (2.0 * half.y - 1.2) / rows as f64;
                    let y = map.min.y + 0.6 + gap * (k as f64 + 0.5);
                    let (x0, x1) = (map.min.x + 0.8, map.max.x - 0.8);
                    if scenario == 3 {
                        let yg = map.max.y - 0.6 - gap * (k as f64 + 0.5);
                        (Vec2::new(x0, y), Vec2::new(x1, yg))
                    } else if i % 2 == 0 {
                        (Vec2::new(x0, y), Vec2::new(x1, y))
                    } else {
                        (Vec2::new(x1, y + gap * 0.3), Vec2::new(x0, y + gap * 0.3))
                    }
                }
                _ => {
                    let p = pick(&starts, &mut rng);
                    let g = pick(&goals, &mut rng);
                    (p, g)
                }
            };
            // scripted spots that land on an obstacle (or another robot) move to a random free one
            let p = if map.is_free(p, ROBOT_R + 0.1) && starts.iter().all(|q| q.dist(p) > 2.0 * ROBOT_R + 0.1) {
                p
            } else {
                pick(&starts, &mut rng)
            };
            let g = if map.is_free(g, ROBOT_R + 0.1) && goals.iter().all(|q| q.dist(g) > 2.0 * ROBOT_R + 0.1) {
                g
            } else {
                pick(&goals, &mut rng)
            };
            starts.push(p);
            goals.push(g);
        }
        for (p, g) in starts.iter().zip(&goals) {
            s.bufs[0].extend_from_slice(&[p.x, p.y, g.x, g.y]);
        }
    })
}

/// Starts an RVO crowd from the input buffer (`sx sy gx gy` per robot, `n` robots).
#[no_mangle]
pub extern "C" fn crowd_init(n: u32) {
    with(|s| {
        let starts = input_pts(s, n as usize, 4, 0);
        let goals = input_pts(s, n as usize, 4, 2);
        let agents = starts
            .into_iter()
            .zip(goals)
            .map(|(pos, goal)| Agent {
                pos,
                vel: Vec2::default(),
                goal,
                radius_m: ROBOT_R,
                v_max_mps: 1.2,
            })
            .collect();
        s.crowd = Some(RvoSim {
            agents,
            map: s.map.clone(),
            cfg: RvoConfig::default(),
        });
    })
}

/// Free spots around `centre` on a sunflower spiral, assigned so that the
/// robot nearest to the centre gets the innermost spot.
fn gather_spots(map: &Map2D, centre: Vec2, positions: &[Vec2]) -> Vec<Vec2> {
    let golden = std::f64::consts::PI * (3.0 - 5f64.sqrt());
    let mut spots = Vec::new();
    let mut k = 0usize;
    while spots.len() < positions.len() && k < 6000 {
        let r = 0.48 * (k as f64).sqrt();
        let th = k as f64 * golden;
        let p = centre + Vec2::new(th.cos(), th.sin()) * r;
        if map.is_free(p, ROBOT_R + 0.1) && spots.iter().all(|q: &Vec2| q.dist(p) > 2.0 * ROBOT_R + 0.1) {
            spots.push(p);
        }
        k += 1;
    }
    let mut order: Vec<usize> = (0..positions.len()).collect();
    order.sort_by(|&i, &j| positions[i].dist(centre).total_cmp(&positions[j].dist(centre)));
    let mut goals = positions.to_vec();
    for (n, i) in order.into_iter().enumerate() {
        if let Some(p) = spots.get(n) {
            goals[i] = *p;
        }
    }
    goals
}

/// Goals that gather the robots whose positions are in the input buffer
/// (`x y` per robot) around `(x, y)`. Buffer 0: `gx gy` per robot.
#[no_mangle]
pub extern "C" fn gather_goals(n: u32, x: f64, y: f64) {
    with(|s| {
        clear_bufs(s);
        let pos = input_pts(s, n as usize, 2, 0);
        let goals = gather_spots(&s.map, Vec2::new(x, y), &pos);
        push_pts(&mut s.bufs[0], &goals);
    })
}

/// Calls every RVO robot to a spot around `(x, y)`.
#[no_mangle]
pub extern "C" fn crowd_gather(x: f64, y: f64) {
    with(|s| {
        let Some(c) = s.crowd.as_mut() else { return };
        let pos: Vec<Vec2> = c.agents.iter().map(|a| a.pos).collect();
        let goals = gather_spots(&c.map, Vec2::new(x, y), &pos);
        for (a, g) in c.agents.iter_mut().zip(goals) {
            a.goal = g;
        }
    })
}

/// Advances the crowd by `k` steps of 0.05 s. Buffer 0: agents `x y vx vy gx gy r`,
/// buffer 3: `[min_gap_over_steps]`. Returns 1 when everyone has arrived.
#[no_mangle]
pub extern "C" fn crowd_step(k: u32) -> u32 {
    with(|s| {
        clear_bufs(s);
        let State { bufs, crowd, .. } = s;
        let Some(c) = crowd.as_mut() else { return 0 };
        let mut gap = f64::INFINITY;
        for _ in 0..k {
            gap = gap.min(c.step());
        }
        if k == 0 {
            gap = c.min_gap();
        }
        for a in &c.agents {
            bufs[0].extend_from_slice(&[a.pos.x, a.pos.y, a.vel.x, a.vel.y, a.goal.x, a.goal.y, a.radius_m]);
        }
        bufs[3].push(gap);
        c.arrived(0.2) as u32
    })
}

/// Prioritized space-time A* for the robots in the input buffer (`sx sy gx gy` per robot)
/// on a grid of `cell` metres. When the given priority order fails, up to
/// `restarts` random orders are tried (prioritized planning is incomplete and
/// its success depends on the order).
///
/// Buffer 0: `[T]` followed by `T` positions `x y` per robot (robots that arrive
/// early wait at their goal); buffer 3: `[attempts]`. Returns 1 when every robot has a plan.
#[no_mangle]
pub extern "C" fn prio_plan(n: u32, cell: f64, restarts: u32) -> u32 {
    with(|s| {
        clear_bufs(s);
        let starts = input_pts(s, n as usize, 4, 0);
        let goals = input_pts(s, n as usize, 4, 2);
        let cell = cell.clamp(0.2, 2.0);
        let sep = (2.0 * ROBOT_R + 0.05).max(cell);
        let mut order: Vec<usize> = (0..starts.len()).collect();
        let mut rng = Rng::new(7);
        for attempt in 0..=restarts {
            if attempt > 0 {
                // Fisher-Yates shuffle of the priority order
                for i in (1..order.len()).rev() {
                    let j = (rng.uniform() * (i + 1) as f64) as usize % (i + 1);
                    order.swap(i, j);
                }
            }
            let st: Vec<Vec2> = order.iter().map(|&i| starts[i]).collect();
            let gl: Vec<Vec2> = order.iter().map(|&i| goals[i]).collect();
            let Some(plans) = prioritized_plan(&s.map, &st, &gl, ROBOT_R, cell, sep, 600) else {
                continue;
            };
            let mut by_robot = vec![Vec::new(); starts.len()];
            for (k, p) in order.iter().zip(plans) {
                by_robot[*k] = p.points;
            }
            let t = by_robot.iter().map(|p| p.len()).max().unwrap_or(0);
            s.bufs[0].push(t as f64);
            for p in &by_robot {
                for k in 0..t {
                    let q = p[k.min(p.len() - 1)];
                    s.bufs[0].extend_from_slice(&[q.x, q.y]);
                }
            }
            s.bufs[3].push((attempt + 1) as f64);
            return 1;
        }
        s.bufs[3].push((restarts + 1) as f64);
        0
    })
}

// ---------------------------------------------------------------- coverage and tours

/// Boustrophedon coverage. Buffers: 0 path `x y`, 1 sweeping flag per point,
/// 3 `[length, sweeps, coverage_ratio]`.
#[no_mangle]
pub extern "C" fn plan_coverage(sx: f64, sy: f64, radius: f64, tool: f64) -> u32 {
    with(|s| {
        clear_bufs(s);
        let r = radius.clamp(0.05, 2.0);
        let t = tool.clamp(0.1, 3.0);
        let plan = coverage::boustrophedon(&s.map, Vec2::new(sx, sy), r, t);
        if plan.path.len() < 2 {
            return 0;
        }
        push_pts(&mut s.bufs[0], &plan.path);
        s.bufs[1].extend(plan.sweeping.iter().map(|&b| b as u8 as f64));
        let ratio = coverage::coverage_ratio(&s.map, &plan, r, t, 0.1);
        s.bufs[3].extend_from_slice(&[path_length(&plan.path), plan.sweeps as f64, ratio]);
        1
    })
}

/// Patrol tour through the `n` goals in the input buffer (`x y` each).
/// `method` 0: nearest neighbour + 2-opt, 1: in the given order.
/// Buffers: 0 path `x y`, 1 visiting order, 3 `[cost]`. Returns 0 if a goal is unreachable.
#[no_mangle]
pub extern "C" fn plan_patrol(method: u32, sx: f64, sy: f64, radius: f64, closed: u32, n: u32) -> u32 {
    with(|s| {
        clear_bufs(s);
        let goals = input_pts(s, n as usize, 2, 0);
        let start = Vec2::new(sx, sy);
        let r = radius.clamp(0.05, 2.0);
        if method == 0 {
            let Some(t) = tour::plan_tour(&s.map, start, &goals, r, closed != 0) else {
                return 0;
            };
            push_pts(&mut s.bufs[0], &t.path);
            s.bufs[1].extend(t.order.iter().map(|&i| i as f64));
            s.bufs[3].push(t.cost_m);
            return 1;
        }
        let g = OccupancyGrid::from_map(&s.map, 0.1, r);
        let mut stops = vec![start];
        stops.extend(goals.iter().copied());
        if closed != 0 {
            stops.push(start);
        }
        let mut path = vec![start];
        for w in stops.windows(2) {
            let Some(p) = grid::astar(&g, w[0], w[1]) else { return 0 };
            path.extend(grid::prune_line_of_sight(&s.map, &p.points, r).into_iter().skip(1));
        }
        push_pts(&mut s.bufs[0], &path);
        s.bufs[1].extend((0..goals.len()).map(|i| i as f64));
        s.bufs[3].push(path_length(&path));
        1
    })
}

// ---------------------------------------------------------------- arm

/// Sets up a planar arm from the input buffer: `[base_x, base_y, limit_rad, l1, l2, ...]`.
#[no_mangle]
pub extern "C" fn arm_set() {
    with(|s| {
        if s.input.len() < 4 {
            return;
        }
        let links = s.input[3..].to_vec();
        s.arm = Some(PlanarArm::new(Vec2::new(s.input[0], s.input[1]), links, s.input[2]));
    })
}

fn arm_space<'a>(arm: &'a PlanarArm, map: &'a Map2D) -> ArmSpace<'a> {
    ArmSpace {
        arm,
        map,
        link_margin_m: 0.06,
    }
}

/// Collision-free IK for the end effector at `(x, y)`. Buffer 0: joint angles. Returns 1 on success.
#[no_mangle]
pub extern "C" fn arm_ik(x: f64, y: f64, seed: u32) -> u32 {
    with(|s| {
        clear_bufs(s);
        let Some(arm) = s.arm.as_ref() else { return 0 };
        let Some(q) = arm_space(arm, &s.map).ik_valid(Vec2::new(x, y), 48, seed as u64) else {
            return 0;
        };
        s.bufs[0].extend_from_slice(&q);
        1
    })
}

/// Joint-space planning from the pose reaching `(px, py)` to the pose reaching `(gx, gy)`.
/// `algo`: 0 RRT, 1 RRT*, 2 RRT-Connect, 3 PRM.
///
/// Buffers: 0 shortcut joint path (dof values per waypoint), 1 raw joint path,
/// 2 tree edges drawn between end-effector positions `x0 y0 x1 y1`,
/// 3 stats `[dof, raw_cost, smooth_cost, iterations, nodes]`, 4 `q_start ++ q_goal`.
/// Returns 1 found, 0 no path, 2 pick pose unreachable, 3 place pose unreachable.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn arm_plan(algo: u32, px: f64, py: f64, gx: f64, gy: f64, iters: u32, seed: u32) -> u32 {
    with(|s| {
        clear_bufs(s);
        let Some(arm) = s.arm.as_ref() else { return 0 };
        let sp = arm_space(arm, &s.map);
        let Some(qa) = sp.ik_valid(Vec2::new(px, py), 64, 1) else {
            return 2;
        };
        let Some(qb) = sp.ik_valid(Vec2::new(gx, gy), 64, 2) else {
            return 3;
        };
        s.bufs[4].extend_from_slice(&qa);
        s.bufs[4].extend_from_slice(&qb);
        let cfg = SamplingConfig {
            step: 0.15,
            goal_bias: 0.1,
            max_iters: (iters as usize).clamp(10, 50_000),
            goal_tolerance: 0.05,
            seed: seed as u64,
        };
        let r: SamplingResult<Vec<f64>> = match algo {
            0 => sampling::rrt(&sp, &qa, &qb, &cfg),
            // RRT* rewiring in joint space is costly: cap its budget to stay interactive
            1 => sampling::rrt_star(
                &sp,
                &qa,
                &qb,
                &SamplingConfig {
                    max_iters: cfg.max_iters.min(3000),
                    ..cfg
                },
                0.6,
            ),
            2 => sampling::rrt_connect(&sp, &qa, &qb, &cfg),
            _ => sampling::prm(&sp, &qa, &qb, (cfg.max_iters / 10).clamp(50, 600), 0.9, seed as u64),
        };
        let mut nodes = push_trees(&mut s.bufs[2], &r.trees, |q| arm.end_effector(q), 6000);
        if algo == 3 {
            nodes = (cfg.max_iters / 10).clamp(50, 600);
        }
        let dof = arm.dof() as f64;
        if !r.found() {
            s.bufs[3].extend_from_slice(&[dof, 0.0, 0.0, r.iterations as f64, nodes as f64]);
            return 0;
        }
        let sc = sampling::shortcut(&sp, &r.path, 300, seed as u64 + 7);
        for q in &sc {
            s.bufs[0].extend_from_slice(q);
        }
        for q in &r.path {
            s.bufs[1].extend_from_slice(q);
        }
        s.bufs[3].extend_from_slice(&[
            dof,
            r.cost,
            sampling::path_cost(&sp, &sc),
            r.iterations as f64,
            nodes as f64,
        ]);
        1
    })
}

/// Whether joint angles in the input buffer are collision-free and within limits.
#[no_mangle]
pub extern "C" fn arm_valid() -> u32 {
    with(|s| {
        let Some(arm) = s.arm.as_ref() else { return 0 };
        let q = s.input.clone();
        (q.len() == arm.dof() && arm_space(arm, &s.map).is_valid(&q)) as u32
    })
}

// ------------------------------------------------------------------ 3D arm dynamics

fn dir_opt(x: f64, y: f64, z: f64) -> Option<V3> {
    let n = (x * x + y * y + z * z).sqrt();
    (n > 1e-9).then(|| [x / n, y / n, z / n])
}

fn push_arm3(b: &mut Vec<f64>, arm: &Arm3, q: &[f64]) {
    let k = arm.kinematics(q);
    for p in k.o.iter().chain(std::iter::once(&k.tool)) {
        b.extend_from_slice(p);
    }
}

fn arm3_space(s: &State) -> Arm3Space<'_> {
    Arm3Space {
        arm: &s.arm3,
        obstacles: &s.obs3,
        margin: 0.01,
    }
}

/// Sets the 3D obstacles from the input buffer: `n` records of
/// `[kind, a, b, c, d, e, f]`, kind 0 = box `min, max`, 1 = sphere `centre, r`.
#[no_mangle]
pub extern "C" fn arm3_obstacles(n: u32) {
    with(|s| {
        s.obs3 = (0..n as usize)
            .filter_map(|i| {
                let r = s.input.get(i * 7..i * 7 + 7)?;
                Some(if r[0] == 0.0 {
                    Obstacle3::Box {
                        min: [r[1], r[2], r[3]],
                        max: [r[4], r[5], r[6]],
                    }
                } else {
                    Obstacle3::Sphere {
                        c: [r[1], r[2], r[3]],
                        r: r[4],
                    }
                })
            })
            .collect();
    })
}

/// Joint origins and tool point (`(dof + 2) × xyz`, buffer 0) of the joint
/// angles in the input buffer. Returns the clearance in mm (negative: collision).
#[no_mangle]
pub extern "C" fn arm3_fk() -> f64 {
    with(|s| {
        clear_bufs(s);
        let q: Vec<f64> = s.input.iter().take(s.arm3.dof()).copied().collect();
        if q.len() < s.arm3.dof() {
            return 0.0;
        }
        let mut b = Vec::new();
        push_arm3(&mut b, &s.arm3, &q);
        s.bufs[0] = b;
        arm3_space(s).clearance(&q) * 1000.0
    })
}

/// Collision-free IK with the tool at `(x, y, z)` pointing along `(dx, dy, dz)`
/// (zero: any direction). Buffer 0 joint angles, buffer 1 arm points.
#[no_mangle]
pub extern "C" fn arm3_ik(x: f64, y: f64, z: f64, dx: f64, dy: f64, dz: f64, seed: u32) -> u32 {
    with(|s| {
        clear_bufs(s);
        let Some(q) = arm3_space(s).ik_valid([x, y, z], dir_opt(dx, dy, dz), 48, seed as u64) else {
            return 0;
        };
        let mut b = Vec::new();
        push_arm3(&mut b, &s.arm3, &q);
        s.bufs[0] = q;
        s.bufs[1] = b;
        1
    })
}

/// Plans a collision-free joint path between two tool targets with
/// RRT-Connect and shortcutting. Buffers: 0 via points (`k × dof`), 2 tree
/// edges as tool positions (`x y z x y z`), 3 `[dof, raw cost, smoothed cost,
/// iterations, nodes]`, 4 `q_pick ++ q_place`. Returns 1 found, 0 no path,
/// 2 pick unreachable, 3 place unreachable.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn arm3_plan(
    px: f64,
    py: f64,
    pz: f64,
    pdx: f64,
    pdy: f64,
    pdz: f64,
    gx: f64,
    gy: f64,
    gz: f64,
    gdx: f64,
    gdy: f64,
    gdz: f64,
    iters: u32,
    seed: u32,
) -> u32 {
    with(|s| {
        clear_bufs(s);
        let sp = arm3_space(s);
        let Some(qa) = sp.ik_valid([px, py, pz], dir_opt(pdx, pdy, pdz), 48, 1) else {
            return 2;
        };
        let Some(qb) = sp.ik_valid([gx, gy, gz], dir_opt(gdx, gdy, gdz), 48, 2) else {
            return 3;
        };
        let cfg = SamplingConfig {
            step: 0.3,
            goal_bias: 0.1,
            max_iters: (iters as usize).clamp(100, 50_000),
            goal_tolerance: 0.05,
            seed: seed as u64,
        };
        let r = sampling::rrt_connect(&sp, &qa, &qb, &cfg);
        let mut edges = Vec::new();
        let mut nodes = 0;
        for t in &r.trees {
            nodes += t.nodes.len();
            for (a, b) in t.edges().iter().take(4000) {
                edges.extend_from_slice(&s.arm3.kinematics(a).tool);
                edges.extend_from_slice(&s.arm3.kinematics(b).tool);
            }
        }
        let dof = s.arm3.dof() as f64;
        let found = r.found();
        let (path, raw, smooth) = if found {
            let p = sampling::shortcut(&sp, &r.path, 300, seed as u64 + 7);
            let c = sampling::path_cost(&sp, &p);
            (p, r.cost, c)
        } else {
            (Vec::new(), 0.0, 0.0)
        };
        s.bufs[2] = edges;
        s.bufs[3] = vec![dof, raw, smooth, r.iterations as f64, nodes as f64];
        s.bufs[4] = [qa, qb].concat();
        s.bufs[0] = path.concat();
        found as u32
    })
}

/// Simulates the arm tracking the via points in the input buffer (`n × dof`)
/// with `controller` (0 PD, 1 PD + gravity, 2 RNE feed-forward + PD,
/// 3 computed torque). The reference is a rest-to-rest quintic per segment at
/// `speed` rad/s peak joint velocity. The plant carries `payload` kg; the
/// controller's model assumes `model_payload` kg.
///
/// Buffers per recorded frame (100 Hz): 0 actual arm points, 1 reference arm
/// points (`(dof + 2) × xyz` each), 2 torques (`dof`), 4 tool error [m];
/// 3 `[duration, frames, max err, rms err, final err, peak |τ|/τmax,
/// energy J, saturated fraction, min clearance m, reference duration]`,
/// 5 torque limits.
#[no_mangle]
pub extern "C" fn arm3_sim(controller: u32, n: u32, speed: f64, payload: f64, model_payload: f64, omega_n: f64) -> u32 {
    with(|s| {
        clear_bufs(s);
        let dof = s.arm3.dof();
        let wps: Vec<Vec<f64>> = s
            .input
            .chunks(dof)
            .take(n as usize)
            .filter(|c| c.len() == dof)
            .map(|c| c.to_vec())
            .collect();
        if wps.is_empty() {
            return 0;
        }
        let mut plant = s.arm3.clone();
        plant.payload_kg = payload.max(0.0);
        let mut model = s.arm3.clone();
        model.payload_kg = model_payload.max(0.0);
        let speed = speed.clamp(0.1, 6.0);
        let traj = JointTrajectory::new(wps, speed, speed * 2.5);
        let cfg = SimConfig {
            controller: match controller {
                0 => Controller::Pd,
                1 => Controller::PdGravity,
                2 => Controller::FeedForward,
                _ => Controller::ComputedTorque,
            },
            omega_n: omega_n.clamp(2.0, 60.0),
            ..SimConfig::default()
        };
        let res = arm3d::simulate(&plant, &model, &traj, &cfg);
        let sp = Arm3Space {
            arm: &plant,
            obstacles: &s.obs3,
            margin: 0.0,
        };
        let (mut act, mut refp, mut tau, mut err) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
        let (mut max_e, mut sum_e2, mut peak, mut min_c) = (0.0f64, 0.0, 0.0f64, f64::INFINITY);
        for f in &res.frames {
            push_arm3(&mut act, &plant, &f.q);
            push_arm3(&mut refp, &plant, &f.q_ref);
            tau.extend_from_slice(&f.tau);
            let e = arm3d::norm({
                let (a, b) = (plant.kinematics(&f.q).tool, plant.kinematics(&f.q_ref).tool);
                [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
            });
            err.push(e);
            max_e = max_e.max(e);
            sum_e2 += e * e;
            for (t, l) in f.tau.iter().zip(&plant.links) {
                peak = peak.max(t.abs() / l.tau_max);
            }
            min_c = min_c.min(sp.clearance(&f.q));
        }
        let nf = res.frames.len().max(1) as f64;
        s.bufs[3] = vec![
            res.frames.last().map_or(0.0, |f| f.t_s),
            res.frames.len() as f64,
            max_e,
            (sum_e2 / nf).sqrt(),
            *err.last().unwrap_or(&0.0),
            peak,
            res.energy_j,
            res.saturated_frac,
            min_c,
            traj.duration_s(),
        ];
        s.bufs[5] = plant.links.iter().map(|l| l.tau_max).collect();
        s.bufs[0] = act;
        s.bufs[1] = refp;
        s.bufs[2] = tau;
        s.bufs[4] = err;
        1
    })
}

// ---------------------------------------------------------------- unattended fleet

/// Battery drawn by the electronics [W]; keeps a waiting robot from being free.
const OPS_IDLE_W: f64 = 40.0;

/// `kind, a, b, c, d` as written by the page (see [`map_obstacles`]).
fn obstacle_of(kind: f64, a: f64, b: f64, c: f64, d: f64) -> Obstacle {
    if kind == 0.0 {
        Obstacle::Rect {
            min: Vec2::new(a.min(c), b.min(d)),
            max: Vec2::new(a.max(c), b.max(d)),
        }
    } else {
        Obstacle::Circle {
            center: Vec2::new(a, b),
            radius_m: c,
        }
    }
}

/// Removes every fleet.
#[no_mangle]
pub extern "C" fn ops_clear() {
    with(|s| s.ops.clear())
}

/// Adds a fleet on the current map (= floor plan) and returns its index.
///
/// `policy`: 0 everything on, 1 robots do not use each other's reports, 2 no
/// recovery (a stuck robot asks for help at once), 3 return to charge at a fixed
/// 20 % instead of from the energy needed to get home, 4 no charger queue (a robot
/// that finds every charger taken asks for help), 5 robots do not back out of each
/// other's way, 6 everything on and all jobs shared by the fleet,
/// 7 robots do not mind people.
///
/// Input buffer: `n_hidden, [kind a b c d visible].., n_chargers, [x y th]..,
/// n_robots, [x y th soc n_goals [x y]..]..`. Returns 999 when it is too short.
#[no_mangle]
pub extern "C" fn ops_add(policy: u32, capacity_wh: f64, sensor_m: f64) -> u32 {
    with(|s| {
        let State { map, input, ops, .. } = s;
        let Some(f) = ops_build(map, input, policy, capacity_wh, sensor_m) else {
            return 999;
        };
        ops.push(f);
        (ops.len() - 1) as u32
    })
}

fn ops_build(map: &Map2D, input: &[f64], policy: u32, capacity_wh: f64, sensor_m: f64) -> Option<Fleet> {
    let mut it = input.iter().copied();
    let mut hidden = Vec::new();
    for _ in 0..it.next()? as usize {
        let obstacle = obstacle_of(it.next()?, it.next()?, it.next()?, it.next()?, it.next()?);
        hidden.push(HiddenObstacle {
            obstacle,
            visible: it.next()? != 0.0,
        });
    }
    let mut chargers = Vec::new();
    for _ in 0..it.next()? as usize {
        chargers.push(Pose2::new(it.next()?, it.next()?, it.next()?));
    }
    let mut cfg = MissionConfig {
        speed_mps: 1.2,
        sensor_range_m: sensor_m,
        turn_clearance_m: 0.9,
        battery: BatteryModel {
            capacity_wh,
            drive_wh_per_m: 1.0,
            idle_w: OPS_IDLE_W,
            // about a minute from empty to full, whatever the capacity
            charge_w: capacity_wh * 60.0,
        },
        share_reports: policy != 1,
        charger_queue: policy != 4,
        pull_over: policy != 5,
        auto_assign: policy == 6,
        ..Default::default()
    };
    cfg.people.enabled = policy != 7;
    if policy == 2 {
        cfg.ladder = RecoveryLadder::new(vec![RecoveryAction::RequestHelp]);
    }
    if policy == 3 {
        cfg.policy = ReturnPolicy {
            reserve_soc: 0.2,
            safety_factor: 0.0,
            ..cfg.policy
        };
    }
    let world = World {
        map: map.clone(),
        hidden,
        chargers,
        waiting: Vec::new(),
    };
    let mut f = Fleet::new(world, cfg);
    for _ in 0..it.next()? as usize {
        let pose = Pose2::new(it.next()?, it.next()?, it.next()?);
        let soc = it.next()?;
        let mut goals = Vec::new();
        for _ in 0..it.next()? as usize {
            goals.push(Vec2::new(it.next()?, it.next()?));
        }
        f.add_robot(pose, goals, soc);
    }
    Some(f)
}

/// Advances every fleet by `k` control periods of 0.1 s; a fleet whose robots
/// have all finished stands still. Returns how many fleets are still running.
#[no_mangle]
pub extern "C" fn ops_step(k: u32) -> u32 {
    with(|s| {
        for f in &mut s.ops {
            for _ in 0..k {
                if f.all_finished() {
                    break;
                }
                f.step();
            }
        }
        s.ops.iter().filter(|f| !f.all_finished()).count() as u32
    })
}

/// Drops an obstacle into every running fleet; `visible` = 0 for one the range
/// sensor cannot see.
#[no_mangle]
pub extern "C" fn ops_add_hidden(kind: u32, a: f64, b: f64, c: f64, d: f64, visible: u32) {
    with(|s| {
        for f in &mut s.ops {
            f.add_hidden(HiddenObstacle {
                obstacle: obstacle_of(kind as f64, a, b, c, d),
                visible: visible != 0,
            });
        }
    })
}

/// Clears an obstacle out of every running fleet (same numbers as when added).
#[no_mangle]
pub extern "C" fn ops_remove_hidden(kind: u32, a: f64, b: f64, c: f64, d: f64) {
    with(|s| {
        for f in &mut s.ops {
            f.remove_hidden(&obstacle_of(kind as f64, a, b, c, d));
        }
    })
}

/// Sends an extra goal to robot `robot` of every fleet.
#[no_mangle]
pub extern "C" fn ops_people(n: u32, seed: u32) {
    with(|s| {
        for f in &mut s.ops {
            f.add_people(n as usize, seed as u64);
        }
    })
}

/// Sends robot `robot` of every fleet to another goal (into the pool where
/// jobs are shared).
#[no_mangle]
pub extern "C" fn ops_add_goal(robot: u32, x: f64, y: f64) {
    with(|s| {
        for f in &mut s.ops {
            if (robot as usize) < f.robots.len() {
                f.add_goal(robot as usize, Vec2::new(x, y));
            }
        }
    })
}

/// State of fleet `i`; returns 1 when all robots have finished. Buffers:
/// 0 per robot `[x, y, th, mode, soc, charger or -1, reached, skipped, goals,
/// driven, distance home, remaining points, of these driven in reverse]`,
/// 1 remaining paths `x y` one after another, 2 per goal `[robot, x, y, outcome]`
/// (0 open, 1 reached, 2 skipped), 3 `[time, reports]`, 4 per hidden obstacle:
/// known to someone (1) or not (0), 5 waiting places `x y` (until `ops_trail`
/// reuses the buffer). Modes: 0 working, 1 returning, 2 charging, 3 recovering,
/// 4 done, 5 stranded, 6 waiting for a charger, 7 clearing the dock,
/// 8 out of the way for another robot.
#[no_mangle]
pub extern "C" fn ops_get(i: u32) -> u32 {
    with(|s| {
        clear_bufs(s);
        let State { ops, bufs, .. } = s;
        let Some(f) = ops.get(i as usize) else { return 0 };
        for r in &f.robots {
            let mode = match r.mode {
                Mode::Working => 0.0,
                Mode::Returning => 1.0,
                Mode::Charging => 2.0,
                Mode::Recovering => 3.0,
                Mode::Done => 4.0,
                Mode::Stranded => 5.0,
                Mode::Queued => 6.0,
                Mode::Clearing => 7.0,
                Mode::Yielding => 8.0,
            };
            let moving = !matches!(r.mode, Mode::Charging | Mode::Done | Mode::Stranded);
            let path = if moving { r.remaining_path() } else { Vec::new() };
            let rev = if r.is_reversing() && moving {
                (r.reverse_until - r.wp + 1).min(path.len())
            } else {
                0
            };
            bufs[0].extend_from_slice(&[
                r.pose.x,
                r.pose.y,
                r.pose.theta_rad,
                mode,
                r.battery.soc(),
                r.charger.map_or(-1.0, |c| c as f64),
                r.reached() as f64,
                r.skipped() as f64,
                r.goals.len() as f64,
                r.odometer_m,
                r.distance_home_m(&f.cfg),
                path.len() as f64,
                rev as f64,
            ]);
            push_pts(&mut bufs[1], &path);
            for (g, o) in r.goals.iter().zip(&r.outcome) {
                let o = match o {
                    None => 0.0,
                    Some(true) => 1.0,
                    Some(false) => 2.0,
                };
                bufs[2].extend_from_slice(&[r.id as f64, g.x, g.y, o]);
            }
        }
        bufs[3].extend_from_slice(&[
            f.t_s,
            f.board.reports.len() as f64,
            f.contacts as f64,
            f.closest_person_m,
        ]);
        for p in &f.people {
            bufs[3].extend_from_slice(&[p.pos.x, p.pos.y, p.facing.x, p.facing.y]);
        }
        if f.cfg.charger_queue {
            push_pts(&mut bufs[5], &f.world.waiting);
        }
        for h in &f.world.hidden {
            let known = f.robots.iter().any(|r| r.known.obstacles.contains(&h.obstacle));
            bufs[4].push(known as u8 as f64);
        }
        f.all_finished() as u32
    })
}

/// Trail of robot `robot` in fleet `i` as `x y` points in buffer 5, from point
/// `from` on (the page keeps what it has already read).
#[no_mangle]
pub extern "C" fn ops_trail(i: u32, robot: u32, from: u32) {
    with(|s| {
        let State { ops, bufs, .. } = s;
        bufs[5].clear();
        if let Some(r) = ops.get(i as usize).and_then(|f| f.robots.get(robot as usize)) {
            push_pts(&mut bufs[5], &r.trail[(from as usize).min(r.trail.len())..]);
        }
    })
}

/// Events of fleet `i` from number `from` on, one JSON object per line, into the
/// text buffer (`text_ptr`); returns its length in bytes.
#[no_mangle]
pub extern "C" fn ops_events(i: u32, from: u32) -> u32 {
    with(|s| {
        let State { ops, text, .. } = s;
        text.clear();
        if let Some(f) = ops.get(i as usize) {
            for e in f.log.iter().skip(from as usize) {
                *text += &e.to_json();
                text.push('\n');
            }
        }
        text.len() as u32
    })
}

/// Pointer to the UTF-8 text buffer.
#[no_mangle]
pub extern "C" fn text_ptr() -> *const u8 {
    with(|s| s.text.as_ptr())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn read(i: u32) -> Vec<f64> {
        with(|s| s.bufs[i as usize].clone())
    }

    fn write(v: &[f64]) {
        let p = input(v.len() as u32);
        unsafe { std::ptr::copy_nonoverlapping(v.as_ptr(), p, v.len()) };
    }

    /// The warehouse mission of `scenes::ops_floor` in the page's input format.
    fn ops_input() -> Vec<f64> {
        map_reset(0.0, 0.0, 20.0, 12.0);
        for x in [6.0, 8.4, 10.8, 13.2] {
            map_add_rect(x, 2.2, x + 1.0, 9.8);
        }
        let mut v = vec![2.0];
        v.extend([0.0, 9.4, 6.2, 10.8, 7.0, 1.0]); // pallet
        v.extend([0.0, 16.6, 0.0, 16.8, 5.0, 0.0]); // glass
        v.push(2.0);
        v.extend([0.45, 3.0, std::f64::consts::PI, 0.45, 7.0, std::f64::consts::PI]);
        v.push(1.0);
        v.extend([2.0, 3.0, 0.0, 0.6, 3.0, 18.5, 10.5, 18.5, 1.2, 4.5, 1.0]);
        v
    }

    #[test]
    fn unattended_fleets() {
        ops_clear();
        write(&ops_input());
        for policy in 0..8 {
            assert_eq!(ops_add(policy, 120.0, 1.5), policy);
        }
        ops_step(20);
        ops_get(0);
        assert_eq!(read(0).len(), 13);
        assert_eq!(read(1).len(), 2 * read(0)[11] as usize);
        assert_eq!(read(2).len(), 4 * 3);
        assert_eq!(read(4), vec![0.0, 0.0]);
        // edits reach every fleet
        ops_add_hidden(1, 10.0, 11.0, 0.3, 0.0, 1);
        ops_get(3);
        assert_eq!(read(4).len(), 3);
        ops_remove_hidden(1, 10.0, 11.0, 0.3, 0.0);
        ops_add_goal(0, 4.0, 9.0);
        assert_eq!(ops_step(20_000), 0);
        assert_eq!(ops_get(0), 1);
        assert_eq!(&read(0)[6..9], &[4.0, 0.0, 4.0]);
        ops_trail(0, 0, 0);
        assert!(read(5).len() > 100);
        let n = ops_events(0, 0) as usize;
        let text = with(|s| s.text.clone());
        assert_eq!(text.len(), n);
        assert!(text.contains("\"kind\":\"returning_to_charger\""));
        write(&[3.0, 1.0]);
        assert_eq!(ops_add(0, 120.0, 1.5), 999);
    }

    #[test]
    fn people_in_the_way() {
        ops_clear();
        write(&ops_input());
        assert_eq!((ops_add(0, 120.0, 1.5), ops_add(7, 120.0, 1.5)), (0, 1));
        ops_people(5, 1);
        ops_step(20_000);
        assert_eq!(ops_get(0), 1);
        let minds = read(3);
        assert_eq!(minds.len(), 4 + 4 * 5);
        assert!(minds[2] == 0.0 && minds[3] > 0.2, "{minds:?}");
        ops_get(1);
        assert!(read(3)[2] > 0.0);
    }

    #[test]
    fn charger_queue_policy() {
        ops_clear();
        let mut v = ops_input();
        // one charger, two robots that both have to charge
        v.truncate(13);
        v.extend([1.0, 0.45, 3.0, std::f64::consts::PI, 2.0]);
        v.extend([2.0, 5.0, 0.0, 0.3, 1.0, 18.5, 10.5]);
        v.extend([2.0, 7.0, 0.0, 0.3, 1.0, 18.5, 8.0]);
        write(&v);
        assert_eq!((ops_add(0, 120.0, 1.5), ops_add(4, 120.0, 1.5)), (0, 1));
        ops_step(50);
        ops_get(0);
        assert_eq!(read(5).len(), 2 * 2);
        assert!((0..2).any(|k| read(0)[13 * k + 3] == 6.0));
        assert_eq!(ops_step(20_000), 0);
        ops_get(0);
        assert!((0..2).all(|k| read(0)[13 * k + 6] == 1.0));
        ops_get(1);
        assert!(read(5).is_empty());
        assert!((0..2).any(|k| read(0)[13 * k + 3] == 5.0));
    }

    #[test]
    fn point_planners_find_paths() {
        map_reset(0.0, 0.0, 20.0, 12.0);
        map_add_rect(8.0, 0.0, 9.0, 9.0);
        for algo in 0..9 {
            assert_eq!(
                plan_point(algo, 1.0, 1.0, 18.0, 1.0, 0.3, 0.2, 4000, 1, 2.0),
                1,
                "algo {algo}"
            );
            assert!(read(0).len() >= 4);
            assert!(read(4).len() >= 4);
        }
        assert_eq!(map_remove_at(8.5, 4.0), 1);
        map_obstacles();
        assert!(read(0).is_empty());
    }

    #[test]
    fn car_methods() {
        map_reset(0.0, 0.0, 30.0, 16.0);
        map_add_rect(12.0, 0.0, 14.0, 8.0);
        for m in 0..4 {
            assert_eq!(plan_car(m, 3.0, 3.0, 0.0, 24.0, 3.0, 0.0, 4.0, 0.5), 1, "method {m}");
            let st = read(3);
            if m < 2 {
                assert_eq!(st[3], 0.0);
            } else {
                // the curves drive straight through the wall
                assert!(st[3] > 0.0);
            }
        }
    }

    #[test]
    fn dwa_global_escapes_trap() {
        // U-shaped trap opening away from the goal
        map_reset(0.0, 0.0, 20.0, 12.0);
        map_add_rect(9.0, 3.0, 10.0, 9.0);
        map_add_rect(6.0, 3.0, 10.0, 4.0);
        map_add_rect(6.0, 8.0, 10.0, 9.0);
        // both methods drive the same course at once
        dwa_clear_movers();
        dwa_clear_robots();
        assert_eq!(dwa_add_robot(7.5, 6.0, 0.0, 0), 0);
        assert_eq!(dwa_add_robot(7.5, 6.0, 0.0, 1), 1);
        dwa_set_goal(17.0, 6.0, 0);
        for _ in 0..800 {
            dwa_step();
        }
        assert_eq!(dwa_get(1), 1, "A* + DWA arrives");
        assert_ne!(dwa_get(0), 1, "DWA alone stays in the trap");
        assert_eq!(dwa_get(2), 9);
    }

    #[test]
    fn multi_robot_methods() {
        map_reset(0.0, 0.0, 14.0, 14.0);
        map_add_circle(7.0, 7.0, 0.8);
        crowd_scenario(8, 0, 1);
        let sg = read(0);
        assert_eq!(sg.len(), 32);
        write(&sg);
        crowd_init(8);
        let mut done = 0;
        for _ in 0..100 {
            done = crowd_step(10);
            if done == 1 {
                break;
            }
        }
        assert_eq!(done, 1);
        write(&sg);
        assert_eq!(prio_plan(8, 0.5, 0), 1);
        let b = read(0);
        assert_eq!(b.len(), 1 + 8 * 2 * b[0] as usize);
        write(&[1.0, 1.0, 13.0, 13.0]);
        gather_goals(2, 3.0, 3.0);
        assert_eq!(read(0).len(), 4);
    }

    #[test]
    fn coverage_patrol_arm() {
        map_reset(0.0, 0.0, 10.0, 8.0);
        map_add_rect(4.0, 3.0, 6.0, 5.0);
        assert_eq!(plan_coverage(0.5, 0.5, 0.25, 0.5), 1);
        assert!(read(3)[2] > 0.8);
        write(&[9.0, 7.0, 1.0, 7.0, 9.0, 1.0, 5.0, 6.5]);
        assert_eq!(plan_patrol(0, 1.0, 1.0, 0.3, 1, 4), 1);
        let opt = read(3)[0];
        assert_eq!(plan_patrol(1, 1.0, 1.0, 0.3, 1, 4), 1);
        assert!(opt <= read(3)[0] + 1e-9);

        let (arm, map, pick, place) = robo_planning::scenes::arm_cell();
        map_reset(map.min.x, map.min.y, map.max.x, map.max.y);
        for o in &map.obstacles {
            match *o {
                Obstacle::Rect { min, max } => map_add_rect(min.x, min.y, max.x, max.y),
                Obstacle::Circle { center, radius_m } => map_add_circle(center.x, center.y, radius_m),
            }
        }
        let mut v = vec![arm.base.x, arm.base.y, arm.q_max_rad[0]];
        v.extend(&arm.link_lengths_m);
        write(&v);
        arm_set();
        assert_eq!(arm_ik(pick.x, pick.y, 1), 1);
        for algo in [0, 2, 3] {
            assert_eq!(
                arm_plan(algo, pick.x, pick.y, place.x, place.y, 20_000, 1),
                1,
                "algo {algo}"
            );
            assert_eq!(read(0).len() % 3, 0);
        }
    }

    #[test]
    fn arm3_dynamics_bindings() {
        // a wall between pick and place
        with(|s| s.input = vec![0.0, 0.25, -0.04, 0.0, 0.95, 0.04, 0.55]);
        arm3_obstacles(1);
        let st = arm3_plan(
            0.55, -0.35, 0.15, 0.0, 0.0, -1.0, 0.55, 0.35, 0.15, 0.0, 0.0, -1.0, 4000, 1,
        );
        assert_eq!(st, 1);
        let wps = with(|s| s.bufs[0].clone());
        let mut max_err = vec![];
        for c in 0..4 {
            with(|s| s.input = wps.clone());
            assert_eq!(arm3_sim(c, (wps.len() / 6) as u32, 1.5, 1.0, 1.0, 15.0), 1);
            let st = with(|s| s.bufs[3].clone());
            max_err.push(st[2]);
        }
        // PD sags, gravity compensation helps, the model-based controllers track
        assert!(max_err[0] > max_err[1] && max_err[1] > max_err[3], "{max_err:?}");
        assert!(max_err[2] < 0.02 && max_err[3] < 0.01, "{max_err:?}");
    }
}
