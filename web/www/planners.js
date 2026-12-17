// Planner jobs over one WebAssembly instance. Used by worker.js (one instance
// per thread) and by app.js as a fallback when Web Workers are unavailable.
// A job is {kind, world, obs, m, ...parameters}; the result holds Float64Arrays.
export function runner(W) {
  const buf = i => new Float64Array(W.memory.buffer, W.buf_ptr(i), W.buf_len(i)).slice();
  const setInput = values => {
    const p = W.input(values.length);
    new Float64Array(W.memory.buffer, p, values.length).set(values);
  };
  const empty = () => new Float64Array(0);
  const setObs3 = obs => {
    setInput(obs.flatMap(o => o.k === 'box' ? [0, ...o.min, ...o.max] : [1, ...o.c, o.r, 0, 0]));
    W.arm3_obstacles(obs.length);
  };
  const target = p => [p.x, p.y, p.z, ...(p.dir || [0, 0, 0])];
  const RUN = {
    // 3D arm: plan the joint path once, then simulate each controller on it
    dynplan(j) {
      setObs3(j.obs3);
      const st = W.arm3_plan(...target(j.pick), ...target(j.place), j.iters, j.seed);
      return { st, wps: buf(0), edges: buf(2), stats: buf(3), ends: buf(4) };
    },
    dyn(j) {
      setObs3(j.obs3);
      setInput(j.wps);
      const ok = W.arm3_sim(j.m, j.n, j.speed, j.payload, j.model, j.wn);
      return { ok, act: buf(0), ref: buf(1), tau: buf(2), st: buf(3), err: buf(4), lim: buf(5) };
    },
    path(j) {
      const ok = W.plan_point(j.m, j.start.x, j.start.y, j.goal.x, j.goal.y, j.radius, j.res, j.iters, j.seed, j.w);
      return { ok, path: buf(0), cells: buf(1), edges: buf(2), st: buf(3), post: buf(4) };
    },
    car(j) {
      const ok = W.plan_car(j.m, j.start.x, j.start.y, j.start.th, j.goal.x, j.goal.y, j.goal.th, j.turnR, j.xyRes);
      return { ok, poses: buf(0), expl: buf(1), hits: buf(2), st: buf(3) };
    },
    arm(j) {
      setInput([0, 0, 2.9, ...j.links]); W.arm_set();
      const st = W.arm_plan(j.m, j.pick.x, j.pick.y, j.place.x, j.place.y, j.iters, j.seed);
      return { st, path: buf(0), edges: buf(2), stats: buf(3), ends: buf(4) };
    },
    clean(j) {
      let ok;
      if (j.m === 0) ok = W.plan_coverage(j.start.x, j.start.y, j.radius, j.tool);
      else {
        setInput(j.wps.flatMap(p => [p.x, p.y]));
        ok = j.wps.length ? W.plan_patrol(j.m - 1, j.start.x, j.start.y, j.radius, j.closed ? 1 : 0, j.wps.length) : 0;
      }
      return ok ? { ok, path: buf(0), aux: buf(1), st: buf(3) } : { ok, path: empty(), aux: empty(), st: empty() };
    },
  };
  return job => {
    const w = job.world;
    if (w) {
      W.map_reset(w.x0, w.y0, w.x1, w.y1);
      for (const o of job.obs || []) {
        if (o.k === 'rect') W.map_add_rect(o.x0, o.y0, o.x1, o.y1); else W.map_add_circle(o.x, o.y, o.r);
      }
    }
    return RUN[job.kind](job);
  };
}
