//! WebAssembly bindings for the browser playground in `web/www`.
//!
//! Plain `extern "C"` functions with numeric arguments, no wasm-bindgen: the
//! page edits one shared [`Map2D`], calls a planner or a simulation step, then
//! reads the result from numbered `f64` output buffers (`buf_ptr` / `buf_len`).

use robo_planning::dwa::{self, DwaConfig, MovingDisc};
use robo_planning::grid::{self, OccupancyGrid};
use robo_planning::hybrid_astar::{self, HybridAStarConfig};
use robo_planning::multi_robot::{Agent, RvoConfig, RvoSim};
use robo_planning::rng::Rng;
use robo_planning::sampling::{self, Point2Space, SamplingConfig};
use robo_planning::{Map2D, Obstacle, Pose2, Vec2};
use std::cell::RefCell;

const NBUF: usize = 4;

struct Dwa {
    pose: Pose2,
    v: f64,
    w: f64,
    goal: Vec2,
    movers: Vec<MovingDisc>,
    trail: Vec<Vec2>,
}

struct State {
    map: Map2D,
    bufs: [Vec<f64>; NBUF],
    dwa: Option<Dwa>,
    crowd: Option<RvoSim>,
}

thread_local! {
    static S: RefCell<State> = RefCell::new(State {
        map: Map2D::new(Vec2::new(0.0, 0.0), Vec2::new(20.0, 12.0)),
        bufs: Default::default(),
        dwa: None,
        crowd: None,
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

// ---------------------------------------------------------------- map

/// Empties the map and sets its bounds.
#[no_mangle]
pub extern "C" fn map_reset(x0: f64, y0: f64, x1: f64, y1: f64) {
    with(|s| {
        s.map = Map2D::new(Vec2::new(x0, y0), Vec2::new(x1, y1));
        if let Some(c) = s.crowd.as_mut() {
            c.map = s.map.clone();
        }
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

/// Plans for a disc robot of radius `margin`.
///
/// `algo`: 0 Dijkstra, 1 A*, 2 weighted A* (w = 2.5), 3 RRT, 4 RRT*, 5 RRT-Connect, 6 PRM.
/// `param`: grid resolution [m] for 0-2, iteration / sample budget for 3-6.
///
/// Buffers: 0 path `x y`, 1 explored cells `x y` (grid), 2 tree edges `x0 y0 x1 y1`
/// (sampling), 3 stats `[cost, expanded_or_iterations, nodes, smoothed_cost]`
/// plus, for sampling planners, the shortcut-smoothed path from index 4 on.
/// Returns 1 when a path was found.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn plan_point(algo: u32, sx: f64, sy: f64, gx: f64, gy: f64, margin: f64, param: f64, seed: u32) -> u32 {
    with(|s| {
        clear_bufs(s);
        let (start, goal) = (Vec2::new(sx, sy), Vec2::new(gx, gy));
        let map = &s.map;
        match algo {
            0..=2 => {
                let res = param.clamp(0.05, 1.0);
                let g = OccupancyGrid::from_map(map, res, margin);
                let w = [0.0, 1.0, 2.5][algo as usize];
                let Some(r) = grid::search(&g, start, goal, w) else {
                    return 0;
                };
                push_pts(&mut s.bufs[0], &r.points);
                push_pts(&mut s.bufs[1], &r.expanded_cells);
                let pruned = grid::prune_line_of_sight(map, &r.points, margin);
                let pruned_len = robo_planning::geometry::path_length(&pruned);
                s.bufs[3].extend_from_slice(&[r.cost_m, r.expanded as f64, r.expanded as f64, pruned_len]);
                push_pts(&mut s.bufs[3], &pruned);
                1
            }
            3..=6 => {
                let sp = Point2Space { map, margin_m: margin };
                let span = (map.max.x - map.min.x).max(map.max.y - map.min.y);
                let cfg = SamplingConfig {
                    step: span / 30.0,
                    goal_bias: 0.05,
                    max_iters: param.clamp(10.0, 50_000.0) as usize,
                    goal_tolerance: span / 60.0,
                    seed: seed as u64,
                };
                let r = match algo {
                    3 => sampling::rrt(&sp, &start, &goal, &cfg),
                    4 => sampling::rrt_star(&sp, &start, &goal, &cfg, span / 10.0),
                    5 => sampling::rrt_connect(&sp, &start, &goal, &cfg),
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
                let mut nodes = 0;
                for t in &r.trees {
                    nodes += t.nodes.len();
                    for (a, b) in t.edges() {
                        s.bufs[2].extend_from_slice(&[a.x, a.y, b.x, b.y]);
                    }
                }
                if !r.found() {
                    s.bufs[3].extend_from_slice(&[0.0, r.iterations as f64, nodes as f64, 0.0]);
                    return 0;
                }
                push_pts(&mut s.bufs[0], &r.path);
                let sc = sampling::shortcut(&sp, &r.path, 300, seed as u64 + 1);
                let sc_cost = sampling::path_cost(&sp, &sc);
                s.bufs[3].extend_from_slice(&[r.cost, r.iterations as f64, nodes as f64, sc_cost]);
                push_pts(&mut s.bufs[3], &sc);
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

/// Hybrid A* for the car. Buffers: 0 poses `x y theta dir`, 1 explored primitive ends `x y`,
/// 3 stats `[length, expanded, cusps]`. Returns 1 when a path was found.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn plan_car(
    sx: f64,
    sy: f64,
    sth: f64,
    gx: f64,
    gy: f64,
    gth: f64,
    turn_r: f64,
    reverse: u32,
    xy_res: f64,
) -> u32 {
    with(|s| {
        clear_bufs(s);
        let cfg = car_cfg(turn_r.clamp(1.0, 20.0), reverse != 0, xy_res.clamp(0.2, 2.0));
        let Some(r) = hybrid_astar::plan(&s.map, Pose2::new(sx, sy, sth), Pose2::new(gx, gy, gth), &cfg) else {
            return 0;
        };
        let mut len = 0.0;
        for (i, (p, d)) in r.poses.iter().zip(&r.directions).enumerate() {
            s.bufs[0].extend_from_slice(&[p.x, p.y, p.theta_rad, *d]);
            if i > 0 {
                len += p.pos().dist(r.poses[i - 1].pos());
            }
        }
        push_pts(&mut s.bufs[1], &r.explored);
        let cusps = r.directions.windows(2).filter(|w| w[0] != w[1]).count();
        s.bufs[3].extend_from_slice(&[len, r.expanded as f64, cusps as f64]);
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

/// Starts a DWA run with the robot at `(x, y, th)` and no goal.
#[no_mangle]
pub extern "C" fn dwa_init(x: f64, y: f64, th: f64) {
    with(|s| {
        s.dwa = Some(Dwa {
            pose: Pose2::new(x, y, th),
            v: 0.0,
            w: 0.0,
            goal: Vec2::new(x, y),
            movers: Vec::new(),
            trail: vec![Vec2::new(x, y)],
        })
    })
}

/// Sets the DWA goal.
#[no_mangle]
pub extern "C" fn dwa_set_goal(x: f64, y: f64) {
    with(|s| {
        if let Some(d) = s.dwa.as_mut() {
            d.goal = Vec2::new(x, y);
            d.trail.clear();
            d.trail.push(d.pose.pos());
        }
    })
}

/// Adds a walking person (disc moving at constant velocity, bouncing off walls).
#[no_mangle]
pub extern "C" fn dwa_add_mover(x: f64, y: f64, vx: f64, vy: f64, r: f64) {
    with(|s| {
        if let Some(d) = s.dwa.as_mut() {
            d.movers.push(MovingDisc {
                pos: Vec2::new(x, y),
                vel: Vec2::new(vx, vy),
                radius_m: r,
            });
        }
    })
}

/// Removes all walking people.
#[no_mangle]
pub extern "C" fn dwa_clear_movers() {
    with(|s| {
        if let Some(d) = s.dwa.as_mut() {
            d.movers.clear();
        }
    })
}

/// One 0.1 s DWA control step (robot and people move).
///
/// Buffers: 0 robot `[x, y, theta, v, w, goal_x, goal_y, clearance]`, 1 predicted rollout `x y`,
/// 2 people `x y r`, 3 trail `x y`. Returns 0 driving, 1 arrived, 2 no admissible command.
#[no_mangle]
pub extern "C" fn dwa_step() -> u32 {
    with(|s| {
        clear_bufs(s);
        let State { map, bufs, dwa, .. } = s;
        let Some(d) = dwa.as_mut() else { return 2 };
        let cfg = dwa_cfg();
        let arrived = d.pose.pos().dist(d.goal) < 0.25;
        let mut status = 0;
        if arrived {
            d.v = 0.0;
            d.w = 0.0;
            status = 1;
        } else {
            match dwa::plan_with_movers(map, &d.movers, d.pose, d.v, d.w, d.goal, &cfg) {
                Some(cmd) => {
                    d.v = cmd.v_mps;
                    d.w = cmd.w_radps;
                    push_pts(&mut bufs[1], &cmd.rollout.iter().map(|p| p.pos()).collect::<Vec<_>>());
                }
                None => {
                    d.v = 0.0;
                    d.w = 0.0;
                    status = 2;
                }
            }
            let p = dwa::rollout(d.pose, d.v, d.w, cfg.dt_s, 1)[1];
            d.pose = p;
            if d.trail.last().is_none_or(|q| q.dist(p.pos()) > 0.05) {
                d.trail.push(p.pos());
            }
        }
        // people walk and bounce off walls and obstacles
        for m in d.movers.iter_mut() {
            let next = m.pos + m.vel * cfg.dt_s;
            if map.is_free(next, m.radius_m) {
                m.pos = next;
            } else {
                let nx = Vec2::new(m.pos.x + m.vel.x * cfg.dt_s, m.pos.y);
                let ny = Vec2::new(m.pos.x, m.pos.y + m.vel.y * cfg.dt_s);
                if !map.is_free(nx, m.radius_m) {
                    m.vel.x = -m.vel.x;
                }
                if !map.is_free(ny, m.radius_m) {
                    m.vel.y = -m.vel.y;
                }
                if map.is_free(nx, m.radius_m) == map.is_free(ny, m.radius_m) {
                    m.vel = m.vel * -1.0;
                }
            }
        }
        let clearance = d
            .movers
            .iter()
            .map(|m| d.pose.pos().dist(m.pos) - m.radius_m)
            .fold(map.clearance(d.pose.pos()), f64::min)
            - cfg.robot_radius_m;
        bufs[0].extend_from_slice(&[
            d.pose.x,
            d.pose.y,
            d.pose.theta_rad,
            d.v,
            d.w,
            d.goal.x,
            d.goal.y,
            clearance,
        ]);
        for m in &d.movers {
            bufs[2].extend_from_slice(&[m.pos.x, m.pos.y, m.radius_m]);
        }
        push_pts(&mut bufs[3], &d.trail);
        status
    })
}

// ---------------------------------------------------------------- crowd (RVO)

/// Starts a crowd of `n` robots. `scenario` 0: antipodal swap on a circle,
/// 1: two groups crossing, 2: random start and goal positions (`seed`).
#[no_mangle]
pub extern "C" fn crowd_init(n: u32, scenario: u32, seed: u32) {
    with(|s| {
        let map = s.map.clone();
        let (c, half) = (
            (map.min + map.max) * 0.5,
            Vec2::new((map.max.x - map.min.x) * 0.5, (map.max.y - map.min.y) * 0.5),
        );
        let rad = half.x.min(half.y) - 0.8;
        let n = n.clamp(2, 60) as usize;
        let r = 0.3;
        let mut rng = Rng::new(seed as u64);
        let mut agents: Vec<Agent> = Vec::new();
        for i in 0..n {
            let (pos, goal) = match scenario {
                0 => {
                    let th = 2.0 * std::f64::consts::PI * i as f64 / n as f64;
                    let p = c + Vec2::new(th.cos(), th.sin()) * rad;
                    (p, c * 2.0 - p)
                }
                1 => {
                    let side = i % 2;
                    let k = (i / 2) as f64;
                    let rows = n.div_ceil(2) as f64;
                    let y = c.y + (k - (rows - 1.0) / 2.0) * (2.0 * half.y - 2.0) / rows.max(1.0);
                    let x0 = map.min.x + 1.0;
                    let x1 = map.max.x - 1.0;
                    if side == 0 {
                        (Vec2::new(x0, y), Vec2::new(x1, y))
                    } else {
                        (Vec2::new(x1, y + 0.3), Vec2::new(x0, y + 0.3))
                    }
                }
                _ => {
                    let mut pick = |taken: &[Vec2]| {
                        for _ in 0..500 {
                            let p = Vec2::new(
                                rng.range(map.min.x + 0.6, map.max.x - 0.6),
                                rng.range(map.min.y + 0.6, map.max.y - 0.6),
                            );
                            if map.is_free(p, r + 0.1) && taken.iter().all(|q| q.dist(p) > 2.0 * r + 0.3) {
                                return p;
                            }
                        }
                        c
                    };
                    let starts: Vec<Vec2> = agents.iter().map(|a| a.pos).collect();
                    let goals: Vec<Vec2> = agents.iter().map(|a| a.goal).collect();
                    (pick(&starts), pick(&goals))
                }
            };
            agents.push(Agent {
                pos,
                vel: Vec2::default(),
                goal,
                radius_m: r,
                v_max_mps: 1.2,
            });
        }
        s.crowd = Some(RvoSim {
            agents,
            map,
            cfg: RvoConfig::default(),
        });
    })
}

/// Gathers every robot around `(x, y)`: goals on a sunflower spiral, the
/// nearest robot getting the innermost free spot.
#[no_mangle]
pub extern "C" fn crowd_gather(x: f64, y: f64) {
    with(|s| {
        let Some(c) = s.crowd.as_mut() else { return };
        let centre = Vec2::new(x, y);
        let spacing = 0.85;
        let golden = std::f64::consts::PI * (3.0 - 5f64.sqrt());
        let mut spots = Vec::new();
        let mut k = 0usize;
        while spots.len() < c.agents.len() && k < 4000 {
            let r = spacing * 0.55 * (k as f64).sqrt();
            let th = k as f64 * golden;
            let p = centre + Vec2::new(th.cos(), th.sin()) * r;
            if c.map.is_free(p, 0.4) {
                spots.push(p);
            }
            k += 1;
        }
        let mut order: Vec<usize> = (0..c.agents.len()).collect();
        order.sort_by(|&i, &j| c.agents[i].pos.dist(centre).total_cmp(&c.agents[j].pos.dist(centre)));
        for (n, i) in order.into_iter().enumerate() {
            c.agents[i].goal = spots.get(n).copied().unwrap_or(c.agents[i].pos);
        }
    })
}

/// Sets the goal of robot `i`.
#[no_mangle]
pub extern "C" fn crowd_set_goal(i: u32, x: f64, y: f64) {
    with(|s| {
        if let Some(a) = s.crowd.as_mut().and_then(|c| c.agents.get_mut(i as usize)) {
            a.goal = Vec2::new(x, y);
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

#[cfg(test)]
mod tests {
    use super::*;

    fn read(i: u32) -> Vec<f64> {
        with(|s| s.bufs[i as usize].clone())
    }

    #[test]
    fn point_planners_find_paths() {
        map_reset(0.0, 0.0, 20.0, 12.0);
        map_add_rect(8.0, 0.0, 9.0, 9.0);
        for algo in 0..7 {
            let param = if algo < 3 { 0.2 } else { 4000.0 };
            assert_eq!(plan_point(algo, 1.0, 1.0, 18.0, 1.0, 0.3, param, 1), 1, "algo {algo}");
            assert!(read(0).len() >= 4);
        }
        assert_eq!(map_remove_at(8.5, 4.0), 1);
        map_obstacles();
        assert!(read(0).is_empty());
    }

    #[test]
    fn car_and_live_modes_run() {
        map_reset(0.0, 0.0, 30.0, 16.0);
        map_add_rect(12.0, 0.0, 14.0, 8.0);
        assert_eq!(plan_car(3.0, 3.0, 0.0, 24.0, 3.0, 0.0, 4.0, 1, 0.5), 1);
        dwa_init(2.0, 12.0, 0.0);
        dwa_set_goal(25.0, 12.0);
        dwa_add_mover(15.0, 12.0, -0.5, 0.0, 0.3);
        let mut st = 0;
        for _ in 0..600 {
            st = dwa_step();
            if st == 1 {
                break;
            }
        }
        assert_eq!(st, 1);
        crowd_init(8, 0, 1);
        let mut done = 0;
        for _ in 0..100 {
            done = crowd_step(10);
            if done == 1 {
                break;
            }
        }
        assert_eq!(done, 1);
    }
}
