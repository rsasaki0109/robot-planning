//! Who does which job, and in what order.
//!
//! [`assign`] spreads open jobs over robots so that the last one finishes as
//! early as possible (and, as a tie-breaker, everybody finishes early): jobs are
//! inserted one by one where they hurt least, then moved and swapped between
//! routes until nothing improves. That is a heuristic, but a fast one: it can
//! run again whenever something changes, which is what [`crate::mission::Fleet`]
//! does with [`crate::mission::MissionConfig::auto_assign`].
//!
//! Everything is in seconds, so a robot that still has to charge or to finish
//! its current job competes on equal terms with one that is free but far away.

/// A robot as the dispatcher sees it.
#[derive(Debug, Clone, PartialEq)]
pub struct Worker {
    /// time until it can start on new jobs (finish the current one, charge)
    pub ready_s: f64,
    /// driving time from where it will be then to each job
    pub to_job_s: Vec<f64>,
    /// driving time its battery allows before it has to charge
    pub range_s: f64,
    /// extra driving for a trip to the charger
    pub charge_trip_s: f64,
    /// charging time per second of driving
    pub charge_ratio: f64,
    /// jobs it has tried and could not do
    pub refused: Vec<usize>,
}

/// Cost of giving a robot a job it has already failed at.
const REFUSED_S: f64 = 1e6;
/// Weight of the summed finishing times against the last one.
const SUM_WEIGHT: f64 = 0.05;

impl Worker {
    /// When it is done with `route`; `between_s[a][b]` is the driving time from
    /// job `a` to job `b`. 0 for an empty route.
    pub fn finish_s(&self, between_s: &[Vec<f64>], route: &[usize]) -> f64 {
        let Some(first) = route.first() else { return 0.0 };
        let drive = self.to_job_s[*first] + route.windows(2).map(|w| between_s[w[0]][w[1]]).sum::<f64>();
        let charge = if drive > self.range_s {
            self.charge_trip_s + (drive - self.range_s) * self.charge_ratio
        } else {
            0.0
        };
        let refused = route.iter().filter(|j| self.refused.contains(j)).count() as f64;
        self.ready_s + drive + charge + refused * REFUSED_S
    }
}

fn score(finish: &[f64]) -> f64 {
    finish.iter().copied().fold(0.0, f64::max) + SUM_WEIGHT * finish.iter().sum::<f64>()
}

/// Best place for job `j`: `(score, worker, position)`.
fn best_insertion(
    workers: &[Worker],
    between_s: &[Vec<f64>],
    routes: &[Vec<usize>],
    finish: &[f64],
    j: usize,
) -> (f64, usize, usize) {
    let mut best = (f64::INFINITY, 0, 0);
    let mut f = finish.to_vec();
    for (w, route) in routes.iter().enumerate() {
        for at in 0..=route.len() {
            let mut r = route.clone();
            r.insert(at, j);
            f[w] = workers[w].finish_s(between_s, &r);
            let s = score(&f);
            if s < best.0 {
                best = (s, w, at);
            }
        }
        f[w] = finish[w];
    }
    best
}

/// Routes (job indices in order) for every worker; each job is in exactly one.
/// Empty when there are no workers.
pub fn assign(workers: &[Worker], between_s: &[Vec<f64>]) -> Vec<Vec<usize>> {
    // two ways to build the first routes; keep what improves to the better result
    let (a, sa) = build(workers, between_s, false);
    let (b, sb) = build(workers, between_s, true);
    if sb < sa - 1e-6 {
        b
    } else {
        a
    }
}

/// Inserts the job that fits best first, or the most awkward one, then improves.
fn build(workers: &[Worker], between_s: &[Vec<f64>], awkward_first: bool) -> (Vec<Vec<usize>>, f64) {
    let n = between_s.len();
    let mut routes = vec![Vec::new(); workers.len()];
    if workers.is_empty() {
        return (routes, 0.0);
    }
    let mut finish = vec![0.0; workers.len()];
    let mut open: Vec<usize> = (0..n).collect();
    while !open.is_empty() {
        let (k, (_, w, at)) = open
            .iter()
            .map(|&j| best_insertion(workers, between_s, &routes, &finish, j))
            .enumerate()
            .min_by(|a, b| {
                let c = a.1 .0.total_cmp(&b.1 .0);
                if awkward_first {
                    c.reverse()
                } else {
                    c
                }
            })
            .unwrap();
        routes[w].insert(at, open.remove(k));
        finish[w] = workers[w].finish_s(between_s, &routes[w]);
    }
    // improve: move a job elsewhere, or swap two
    for _ in 0..100 {
        let before = score(&finish);
        for j in 0..n {
            let w = routes.iter().position(|r| r.contains(&j)).unwrap();
            let old = (routes.clone(), finish.clone());
            routes[w].retain(|x| *x != j);
            finish[w] = workers[w].finish_s(between_s, &routes[w]);
            let (s, v, at) = best_insertion(workers, between_s, &routes, &finish, j);
            if s < score(&old.1) - 1e-6 {
                routes[v].insert(at, j);
                finish[v] = workers[v].finish_s(between_s, &routes[v]);
            } else {
                (routes, finish) = old;
            }
        }
        for a in 0..n {
            for b in 0..a {
                let swapped: Vec<Vec<usize>> = routes
                    .iter()
                    .map(|r| {
                        let other = |x: &usize| {
                            if *x == a {
                                b
                            } else if *x == b {
                                a
                            } else {
                                *x
                            }
                        };
                        r.iter().map(other).collect()
                    })
                    .collect();
                let f: Vec<f64> = workers
                    .iter()
                    .zip(&swapped)
                    .map(|(w, r)| w.finish_s(between_s, r))
                    .collect();
                if score(&f) < score(&finish) - 1e-6 {
                    routes = swapped;
                    finish = f;
                }
            }
        }
        if score(&finish) > before - 1e-6 {
            break;
        }
    }
    let s = score(&finish);
    (routes, s)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rng::Rng;
    use crate::Vec2;

    fn worker(at: Vec2, jobs: &[Vec2]) -> Worker {
        Worker {
            ready_s: 0.0,
            to_job_s: jobs.iter().map(|j| j.dist(at)).collect(),
            range_s: 1e9,
            charge_trip_s: 0.0,
            charge_ratio: 0.0,
            refused: Vec::new(),
        }
    }
    fn between(jobs: &[Vec2]) -> Vec<Vec<f64>> {
        jobs.iter().map(|a| jobs.iter().map(|b| a.dist(*b)).collect()).collect()
    }
    fn total(ws: &[Worker], b: &[Vec<f64>], routes: &[Vec<usize>]) -> f64 {
        let f: Vec<f64> = ws.iter().zip(routes).map(|(w, r)| w.finish_s(b, r)).collect();
        score(&f)
    }
    /// Every way to place jobs `j..` into the routes.
    fn exact(ws: &[Worker], b: &[Vec<f64>], routes: &mut Vec<Vec<usize>>, j: usize) -> f64 {
        if j == b.len() {
            return total(ws, b, routes);
        }
        let mut best = f64::INFINITY;
        for w in 0..ws.len() {
            for at in 0..=routes[w].len() {
                routes[w].insert(at, j);
                best = best.min(exact(ws, b, routes, j + 1));
                routes[w].remove(at);
            }
        }
        best
    }

    #[test]
    fn close_to_the_best_assignment() {
        let mut rng = Rng::new(3);
        let (mut sum, mut worst) = (0.0, 0.0f64);
        for _ in 0..40 {
            let mut p = || Vec2::new(rng.range(0.0, 20.0), rng.range(0.0, 12.0));
            let jobs: Vec<Vec2> = (0..5).map(|_| p()).collect();
            let ws: Vec<Worker> = (0..3).map(|_| worker(p(), &jobs)).collect();
            let b = between(&jobs);
            let routes = assign(&ws, &b);
            let mut all: Vec<usize> = routes.concat();
            all.sort();
            assert_eq!(all, [0, 1, 2, 3, 4]);
            let ratio = total(&ws, &b, &routes) / exact(&ws, &b, &mut vec![Vec::new(); 3], 0);
            sum += ratio;
            worst = worst.max(ratio);
        }
        assert!(sum / 40.0 < 1.03 && worst < 1.3, "mean {} worst {worst}", sum / 40.0);
    }

    #[test]
    fn busy_empty_and_refusing_robots_get_less() {
        let jobs = [Vec2::new(5.0, 0.0), Vec2::new(6.0, 0.0)];
        let b = between(&jobs);
        let near = worker(Vec2::new(4.0, 0.0), &jobs);
        let far = worker(Vec2::new(15.0, 0.0), &jobs);
        assert_eq!(assign(&[near.clone(), far.clone()], &b), [vec![0, 1], vec![]]);
        let mut busy = near.clone();
        busy.ready_s = 60.0;
        assert_eq!(assign(&[busy, far.clone()], &b), [vec![], vec![1, 0]]);
        let mut empty = near.clone();
        (empty.range_s, empty.charge_trip_s, empty.charge_ratio) = (0.0, 40.0, 1.0);
        assert_eq!(assign(&[empty, far.clone()], &b), [vec![], vec![1, 0]]);
        let mut refusing = near;
        refusing.refused = vec![1];
        assert_eq!(assign(&[refusing, far], &b), [vec![0], vec![1]]);
        assert!(assign(&[], &b).is_empty());
    }
}
