//! People walking around where the robots work.
//!
//! [`safe_speed`] is the robot's side: how fast it may drive along its path
//! right now, given where the people it sees are and how they move. [`Person`]
//! is the simulated other side, used by [`crate::mission::Fleet`]: somebody who
//! walks from place to place, steps around robots and turns back when there is
//! no way past.

use crate::geometry::{Map2D, Vec2};
use crate::grid::{astar, nearest_free, prune_line_of_sight, OccupancyGrid};

/// How a robot behaves around people.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PeopleConfig {
    /// react to people at all; off, only the bumper stops the robot
    pub enabled: bool,
    /// how far people are recognised (in line of sight) [m]
    pub range_m: f64,
    /// free space the robot leaves to a person [m]
    pub stop_m: f64,
    /// it starts slowing down at this distance [m]
    pub slow_m: f64,
    /// how far ahead it predicts people to keep walking as they do [s]
    pub horizon_s: f64,
    /// patience before it drives around a person or backs out [s]
    pub wait_s: f64,
}

impl Default for PeopleConfig {
    fn default() -> Self {
        Self {
            enabled: true,
            range_m: 4.0,
            stop_m: 0.4,
            slow_m: 1.5,
            horizon_s: 1.5,
            wait_s: 3.0,
        }
    }
}

/// Speed a robot does not go below only because somebody is near [m/s].
const CREEP_MPS: f64 = 0.3;
/// A robot also has to be safe if somebody stops, over this time [s].
const STOP_HORIZON_S: f64 = 0.6;
/// Space people leave to a robot when they walk past it [m].
const PERSON_GAP_M: f64 = 0.3;
/// Somebody who cannot get past a robot goes somewhere else after this [s].
const PERSON_PATIENCE_S: f64 = 6.0;

/// Point `s` metres along `path`.
fn along(path: &[Vec2], mut s: f64) -> Vec2 {
    for w in path.windows(2) {
        let d = w[0].dist(w[1]);
        if s <= d && d > 0.0 {
            return w[0].lerp(w[1], s / d);
        }
        s -= d;
    }
    path[path.len() - 1]
}

/// Highest speed up to `cruise_mps` at which a robot of radius `radius_m` that
/// follows `path` (from its own position on) keeps [`PeopleConfig::stop_m`] to
/// everybody over the horizon, and who limits it. It may always move away from
/// a person who has come closer than that.
pub fn safe_speed(
    path: &[Vec2],
    radius_m: f64,
    cruise_mps: f64,
    people: &[Person],
    cfg: &PeopleConfig,
) -> (f64, Option<usize>) {
    const LEVELS: usize = 8;
    const STEPS: usize = 10;
    let Some(here) = path.first().copied() else {
        return (cruise_mps, None);
    };
    let mut best = (cruise_mps, None);
    for (i, p) in people.iter().enumerate() {
        let touch = radius_m + p.radius_m;
        let now = p.pos.dist(here) - touch;
        // the closer, the slower
        let near = (cruise_mps * now / cfg.slow_m).clamp(CREEP_MPS.min(cruise_mps), cruise_mps);
        let keep = cfg.stop_m.min(now) - 1e-6;
        let ok = |v: f64| {
            (1..=STEPS).all(|k| {
                let t = cfg.horizon_s * k as f64 / STEPS as f64;
                let robot = along(path, v * t);
                // they may walk on, or stop where they are
                (p.pos + p.vel * t).dist(robot) - touch >= keep
                    && (t > STOP_HORIZON_S || p.pos.dist(robot) - touch >= keep)
            })
        };
        let v = (1..=LEVELS)
            .rev()
            .map(|k| near * k as f64 / LEVELS as f64)
            .find(|v| ok(*v))
            .unwrap_or(0.0);
        if v < best.0 {
            best = (v, Some(i));
        }
    }
    best
}

/// Somebody walking in a loop through `route`.
#[derive(Debug, Clone, PartialEq)]
pub struct Person {
    /// position
    pub pos: Vec2,
    /// velocity [m/s]; zero while standing
    pub vel: Vec2,
    /// unit vector they face
    pub facing: Vec2,
    /// radius [m]
    pub radius_m: f64,
    /// walking speed [m/s]
    pub speed_mps: f64,
    /// places visited in turn, over and over
    pub route: Vec<Vec2>,
    next: usize,
    path: Vec<Vec2>,
    /// time without getting closer to the next place [s]
    waited_s: f64,
    /// shortest way left to it so far [m]
    left_m: f64,
    /// until the path is planned afresh [s]
    replan_s: f64,
}

impl Person {
    /// Starts at the first place of `route`, which must not be empty.
    pub fn new(route: Vec<Vec2>, speed_mps: f64) -> Self {
        Self {
            pos: route[0],
            vel: Vec2::new(0.0, 0.0),
            facing: Vec2::new(1.0, 0.0),
            radius_m: 0.25,
            speed_mps,
            next: 1 % route.len(),
            route,
            path: Vec::new(),
            waited_s: 0.0,
            left_m: f64::INFINITY,
            replan_s: 0.0,
        }
    }

    /// Walks for `dt_s`. `grid` is the map inflated by the person's radius,
    /// `others` are discs to step around (centre, radius).
    pub fn step(&mut self, dt_s: f64, map: &Map2D, grid: &OccupancyGrid, others: &[(Vec2, f64)]) {
        if self.route.len() < 2 {
            return;
        }
        let goal = self.route[self.next];
        if self.pos.dist(goal) < 0.3 || self.waited_s > PERSON_PATIENCE_S {
            self.go_on();
        }
        self.replan_s -= dt_s;
        if self.replan_s <= 0.0 {
            self.replan_s = 2.0;
            let to = self.route[self.next];
            let way = |map: &Map2D, grid: &OccupancyGrid| {
                let s = nearest_free(grid, self.pos, 1.0)?;
                let p = astar(grid, s, nearest_free(grid, to, 0.5)?)?;
                Some(prune_line_of_sight(map, &p.points, self.radius_m))
            };
            // around the robots close by, or through them if there is no other way
            let near = others.iter().filter(|(o, _)| o.dist(self.pos) < 3.0);
            let mut with = map.clone();
            for (o, r) in near.clone() {
                with = with.circle(o.x, o.y, r + PERSON_GAP_M);
            }
            let around = near
                .clone()
                .next()
                .and_then(|_| way(&with, &OccupancyGrid::from_map(&with, 0.2, self.radius_m)));
            match around.or_else(|| way(map, grid)) {
                Some(p) => self.path = p,
                None => self.go_on(),
            }
        }
        let left = self.path.windows(2).map(|w| w[0].dist(w[1])).sum::<f64>()
            + self.path.first().map_or(0.0, |q| q.dist(self.pos));
        self.waited_s += dt_s;
        if left < self.left_m - 0.2 {
            self.left_m = left;
            self.waited_s = 0.0;
        }
        while self.path.first().is_some_and(|q| q.dist(self.pos) < 0.15) {
            self.path.remove(0);
        }
        self.vel = Vec2::new(0.0, 0.0);
        let Some(target) = self.path.first().copied() else {
            return;
        };
        let ahead = (target - self.pos) * (1.0 / target.dist(self.pos));
        let step = (self.speed_mps * dt_s).min(target.dist(self.pos));
        // straight on if possible, else the smallest side step that works
        for deg in [
            0.0f64, 20.0, -20.0, 40.0, -40.0, 60.0, -60.0, 80.0, -80.0, 100.0, -100.0,
        ] {
            let (s, c) = deg.to_radians().sin_cos();
            let dir = Vec2::new(ahead.x * c - ahead.y * s, ahead.x * s + ahead.y * c);
            let np = self.pos + dir * step;
            // look a little further than the step itself
            let far = self.pos + dir * step.max(0.3);
            let wall = |q: Vec2| !map.is_free(q, self.radius_m) && map.clearance(q) < map.clearance(self.pos);
            let robot = others.iter().any(|(o, r)| {
                let keep = r + self.radius_m + PERSON_GAP_M;
                far.dist(*o) < keep && far.dist(*o) < self.pos.dist(*o)
            });
            if wall(np) || wall(far) || robot {
                continue;
            }
            self.vel = (np - self.pos) * (1.0 / dt_s);
            self.pos = np;
            self.facing = dir;
            return;
        }
        self.facing = ahead;
    }
    /// Turns to the next place.
    fn go_on(&mut self) {
        self.next = (self.next + 1) % self.route.len();
        self.waited_s = 0.0;
        self.left_m = f64::INFINITY;
        self.replan_s = 0.0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn slows_down_stops_and_drives_away() {
        let cfg = PeopleConfig::default();
        let path = [Vec2::new(0.0, 0.0), Vec2::new(10.0, 0.0)];
        let at = |x: f64, y: f64, vx: f64, vy: f64| {
            let mut p = Person::new(vec![Vec2::new(x, y)], 1.0);
            p.vel = Vec2::new(vx, vy);
            p
        };
        let v = |p: Person| safe_speed(&path, 0.35, 1.2, &[p], &cfg).0;
        assert_eq!(safe_speed(&path, 0.35, 1.2, &[], &cfg), (1.2, None));
        // far away, then ever closer
        assert_eq!(v(at(6.0, 0.0, 0.0, 0.0)), 1.2);
        let (a, b, c) = (
            v(at(2.0, 0.0, 0.0, 0.0)),
            v(at(1.5, 0.0, 0.0, 0.0)),
            v(at(1.0, 0.0, 0.0, 0.0)),
        );
        assert!(1.2 > a && a > b && b > c && c < 0.05, "{a} {b} {c}");
        // about to cross in front of the robot
        assert!(v(at(1.8, 1.5, 0.0, -1.0)) < v(at(1.8, 1.5, 0.0, 1.0)));
        // somebody right behind does not pin it down
        assert!(v(at(-0.8, 0.0, 0.0, 0.0)) >= CREEP_MPS);
    }

    #[test]
    fn walks_the_route_around_a_robot() {
        let map = Map2D::new(Vec2::new(0.0, 0.0), Vec2::new(10.0, 4.0));
        let grid = OccupancyGrid::from_map(&map, 0.1, 0.25);
        let mut p = Person::new(vec![Vec2::new(1.0, 2.0), Vec2::new(9.0, 2.0)], 1.0);
        let robot = (Vec2::new(5.0, 2.0), 0.35);
        let mut reached = false;
        for _ in 0..200 {
            p.step(0.1, &map, &grid, &[robot]);
            assert!(p.pos.dist(robot.0) > 0.6);
            reached |= p.pos.x > 8.6;
        }
        assert!(reached);
    }
}
