// robo-planning playground: canvas UI over the WebAssembly bindings in ../src/lib.rs.

// ------------------------------------------------------------------ wasm
const wasmUrl = 'robo_planning_web.wasm';
const { instance } = await WebAssembly.instantiateStreaming(fetch(wasmUrl), {})
  .catch(async () => WebAssembly.instantiate(await (await fetch(wasmUrl)).arrayBuffer(), {}));
const W = instance.exports;
const buf = i => new Float64Array(W.memory.buffer, W.buf_ptr(i), W.buf_len(i)).slice();
function setInput(values) {
  const p = W.input(values.length);
  new Float64Array(W.memory.buffer, p, values.length).set(values);
}

// ------------------------------------------------------------------ helpers
const $ = id => document.getElementById(id);
const cv = $('cv'), ctx = cv.getContext('2d');
const PI = Math.PI, hypot = Math.hypot;
const lerp = (a, b, t) => a + (b - a) * t;
const C = {
  free: '#fbfaf7', obst: '#2b3040', infl: 'rgba(43,48,64,0.10)', grid: '#efede6',
  path: '#2563eb', post: '#16a34a', tree: 'rgba(100,116,139,0.45)', start: '#16a34a', goal: '#dc2626',
  rev: '#dc2626', people: '#f59e0b', roll: '#a855f7', global: 'rgba(37,99,235,0.35)', hit: '#dc2626',
};
function toast(msg, ms = 1800) { const t = $('toast'); t.textContent = msg; t.classList.add('show'); clearTimeout(toast.h); toast.h = setTimeout(() => t.classList.remove('show'), ms); }
function bindRange(id, fmt = v => v) {
  const el = $(id), o = $(id + 'O');
  const upd = () => { if (o) o.textContent = fmt(+el.value); };
  el.addEventListener('input', upd); upd();
  return el;
}
function stats(text, mono = false) { const s = $('stats'); s.textContent = text; s.classList.toggle('mono', mono); }
let seedRng = 12345;
const rand = () => ((seedRng = (seedRng * 1103515245 + 12345) % 2147483648) / 2147483648);

// ------------------------------------------------------------------ view (world <-> canvas)
let view = { s: 1, ox: 0, oy: 0 }, world = { x0: 0, y0: 0, x1: 20, y1: 12 }, dpr = 1;
function fit() {
  dpr = window.devicePixelRatio || 1;
  const r = cv.getBoundingClientRect();
  cv.width = Math.round(r.width * dpr); cv.height = Math.round(r.height * dpr);
  const pad = 16, ww = world.x1 - world.x0, wh = world.y1 - world.y0;
  const s = Math.min((r.width - 2 * pad) / ww, (r.height - 2 * pad) / wh);
  view = { s, ox: (r.width - s * ww) / 2, oy: (r.height - s * wh) / 2 };
}
const X = x => view.ox + (x - world.x0) * view.s;
const Y = y => view.oy + (world.y1 - y) * view.s;
const toWorld = (px, py) => ({ x: world.x0 + (px - view.ox) / view.s, y: world.y1 - (py - view.oy) / view.s });

function clearCanvas() {
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.fillStyle = '#f4f3ef';
  ctx.fillRect(0, 0, cv.width, cv.height);
  ctx.fillStyle = C.free;
  ctx.fillRect(X(world.x0), Y(world.y1), (world.x1 - world.x0) * view.s, (world.y1 - world.y0) * view.s);
  const step = (world.x1 - world.x0) > 30 ? 5 : (world.x1 - world.x0) < 8 ? 0.5 : 1;
  ctx.strokeStyle = C.grid; ctx.lineWidth = 1; ctx.beginPath();
  for (let x = Math.ceil(world.x0 / step) * step; x <= world.x1; x += step) { ctx.moveTo(X(x), Y(world.y0)); ctx.lineTo(X(x), Y(world.y1)); }
  for (let y = Math.ceil(world.y0 / step) * step; y <= world.y1; y += step) { ctx.moveTo(X(world.x0), Y(y)); ctx.lineTo(X(world.x1), Y(y)); }
  ctx.stroke();
}
function drawObstacles(obs, inflate = 0) {
  for (const pass of inflate > 0 ? [1, 0] : [0]) {
    const m = pass ? inflate : 0;
    ctx.fillStyle = pass ? C.infl : C.obst;
    for (const o of obs) {
      ctx.beginPath();
      if (o.k === 'rect') {
        if (m > 0) ctx.roundRect(X(o.x0 - m), Y(o.y1 + m), (o.x1 - o.x0 + 2 * m) * view.s, (o.y1 - o.y0 + 2 * m) * view.s, m * view.s);
        else ctx.rect(X(o.x0), Y(o.y1), (o.x1 - o.x0) * view.s, (o.y1 - o.y0) * view.s);
      } else ctx.arc(X(o.x), Y(o.y), (o.r + m) * view.s, 0, 2 * PI);
      ctx.fill();
    }
  }
  ctx.strokeStyle = C.obst; ctx.lineWidth = 2;
  ctx.strokeRect(X(world.x0), Y(world.y1), (world.x1 - world.x0) * view.s, (world.y1 - world.y0) * view.s);
}
function polyline(pts, stride, color, width, dash = [], upto = Infinity) {
  const n = Math.min(pts.length / stride, upto);
  if (n < 2) return;
  ctx.strokeStyle = color; ctx.lineWidth = width; ctx.setLineDash(dash); ctx.lineJoin = 'round'; ctx.lineCap = 'round';
  ctx.beginPath(); ctx.moveTo(X(pts[0]), Y(pts[1]));
  for (let i = 1; i < n; i++) ctx.lineTo(X(pts[i * stride]), Y(pts[i * stride + 1]));
  ctx.stroke(); ctx.setLineDash([]);
}
function edges(e, color, upto = Infinity) {
  const n = Math.min(e.length / 4, upto);
  ctx.strokeStyle = color; ctx.lineWidth = 1; ctx.beginPath();
  for (let i = 0; i < n; i++) { const k = 4 * i; ctx.moveTo(X(e[k]), Y(e[k + 1])); ctx.lineTo(X(e[k + 2]), Y(e[k + 3])); }
  ctx.stroke();
}
function disc(x, y, r, fill, stroke = null, lw = 2) {
  ctx.beginPath(); ctx.arc(X(x), Y(y), Math.max(r * view.s, 3), 0, 2 * PI);
  if (fill) { ctx.fillStyle = fill; ctx.fill(); }
  if (stroke) { ctx.strokeStyle = stroke; ctx.lineWidth = lw; ctx.stroke(); }
}
function marker(p, color, label) {
  ctx.beginPath(); ctx.arc(X(p.x), Y(p.y), 9, 0, 2 * PI); ctx.fillStyle = color; ctx.fill();
  ctx.strokeStyle = '#fff'; ctx.lineWidth = 2.5; ctx.stroke();
  ctx.fillStyle = '#fff'; ctx.font = 'bold 11px system-ui'; ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
  ctx.fillText(label, X(p.x), Y(p.y) + 0.5);
}
function car(p, color, alpha = 1) {
  // rear-axle pose; body 4.6 m x 1.9 m, rear overhang 0.9 m
  ctx.save(); ctx.globalAlpha = alpha;
  ctx.translate(X(p.x), Y(p.y)); ctx.rotate(-p.th);
  const s = view.s, L = 4.6, Wd = 1.9, back = 0.9;
  ctx.fillStyle = color; ctx.strokeStyle = '#fff'; ctx.lineWidth = 1.5;
  ctx.beginPath(); ctx.roundRect(-back * s, -Wd / 2 * s, L * s, Wd * s, 0.35 * s); ctx.fill(); ctx.stroke();
  ctx.fillStyle = 'rgba(255,255,255,0.75)';
  ctx.beginPath(); ctx.roundRect((L - back - 1.5) * s, -0.75 * s, 0.7 * s, 1.5 * s, 0.15 * s); ctx.fill();
  ctx.beginPath(); ctx.moveTo((L - back - 0.2) * s, 0); ctx.lineTo((L - back - 0.65) * s, 0.35 * s); ctx.lineTo((L - back - 0.65) * s, -0.35 * s); ctx.closePath(); ctx.fill();
  ctx.restore();
}
function robotDisc(x, y, th, r, color) {
  disc(x, y, r, color, '#fff', 2);
  ctx.strokeStyle = '#fff'; ctx.lineWidth = 2.5; ctx.beginPath();
  ctx.moveTo(X(x), Y(y)); ctx.lineTo(X(x + r * Math.cos(th)), Y(y + r * Math.sin(th))); ctx.stroke();
}
// position and heading at arc length fraction t along a polyline
function along(pts, t) {
  const n = pts.length / 2;
  if (n < 2) return { x: pts[0], y: pts[1], th: 0, i: 0 };
  let total = 0; const seg = [];
  for (let i = 1; i < n; i++) { const l = hypot(pts[2 * i] - pts[2 * i - 2], pts[2 * i + 1] - pts[2 * i - 1]); seg.push(l); total += l; }
  let s = Math.max(0, Math.min(1, t)) * total;
  for (let i = 0; i < seg.length; i++) {
    if (s <= seg[i] || i === seg.length - 1) {
      const u = seg[i] > 0 ? Math.min(1, s / seg[i]) : 0;
      const ax = pts[2 * i], ay = pts[2 * i + 1], bx = pts[2 * i + 2], by = pts[2 * i + 3];
      return { x: lerp(ax, bx, u), y: lerp(ay, by, u), th: Math.atan2(by - ay, bx - ax), i };
    }
    s -= seg[i];
  }
}
const pathLen = pts => { let l = 0; for (let i = 2; i < pts.length; i += 2) l += hypot(pts[i] - pts[i - 2], pts[i + 1] - pts[i - 1]); return l; };

// ------------------------------------------------------------------ environments
const R = (x0, y0, x1, y1) => ({ k: 'rect', x0: Math.min(x0, x1), y0: Math.min(y0, y1), x1: Math.max(x0, x1), y1: Math.max(y0, y1) });
const D = (x, y, r) => ({ k: 'circle', x, y, r });
const P = (x, y, th = 0) => ({ x, y, th });
function forestObs(w, h, n, seed, keep) {
  seedRng = seed; const obs = [];
  for (let tries = 0; obs.length < n && tries < 4000; tries++) {
    const r = 0.25 + 0.55 * rand(), x = lerp(r, w - r, rand()), y = lerp(r, h - r, rand());
    if (keep.some(p => hypot(p.x - x, p.y - y) < r + 1.0)) continue;
    if (obs.some(o => hypot(o.x - x, o.y - y) < o.r + r + 0.55)) continue;
    obs.push(D(x, y, r));
  }
  return obs;
}
function mazeObs(cols, rows, cell, seed) {
  // recursive-backtracker maze; walls are thin boxes
  seedRng = seed;
  const t = 0.18, vis = new Set(), right = new Set(), up = new Set();
  const stack = [[0, 0]]; vis.add('0,0');
  while (stack.length) {
    const [cx, cy] = stack[stack.length - 1];
    const nb = [[1, 0], [-1, 0], [0, 1], [0, -1]].map(([dx, dy]) => [cx + dx, cy + dy, dx, dy])
      .filter(([x, y]) => x >= 0 && y >= 0 && x < cols && y < rows && !vis.has(x + ',' + y));
    if (!nb.length) { stack.pop(); continue; }
    const [nx, ny, dx, dy] = nb[Math.floor(rand() * nb.length)];
    if (dx === 1) right.add(cx + ',' + cy); if (dx === -1) right.add(nx + ',' + ny);
    if (dy === 1) up.add(cx + ',' + cy); if (dy === -1) up.add(nx + ',' + ny);
    vis.add(nx + ',' + ny); stack.push([nx, ny]);
  }
  const obs = [];
  for (let x = 0; x < cols; x++) for (let y = 0; y < rows; y++) {
    if (x < cols - 1 && !right.has(x + ',' + y)) obs.push(R((x + 1) * cell - t / 2, y * cell - t / 2, (x + 1) * cell + t / 2, (y + 1) * cell + t / 2));
    if (y < rows - 1 && !up.has(x + ',' + y)) obs.push(R(x * cell - t / 2, (y + 1) * cell - t / 2, (x + 1) * cell + t / 2, (y + 1) * cell + t / 2));
  }
  return obs;
}
const officeObs = () => [
  R(0, 6, 3.5, 6.3), R(4.7, 6, 8.5, 6.3), R(8.2, 6.3, 8.5, 12), R(8.2, 0, 8.5, 4.2),
  R(11.5, 0, 11.8, 3), R(11.5, 4.2, 11.8, 8.5), R(11.8, 8.2, 16, 8.5), R(17.2, 8.2, 20, 8.5),
  R(1.2, 1.2, 3.2, 2.4), R(13.5, 1.5, 15.5, 3.5), D(5.5, 9, 0.6), D(17, 5.5, 0.5),
];
const ENVS = {
  path: {
    warehouse: { label: 'Warehouse aisles', build: () => ({ world: { x0: 0, y0: 0, x1: 20, y1: 12 }, obs: [R(3.5, 0, 4.7, 8), R(7, 4, 8.2, 12), R(10.5, 0, 11.7, 8), R(14, 4, 15.2, 12), D(17.5, 6, 0.6), D(1.8, 8, 0.5)], start: P(1, 1), goal: P(18.8, 10.8) }) },
    maze: { label: 'Maze', build: () => ({ world: { x0: 0, y0: 0, x1: 20, y1: 12 }, obs: mazeObs(10, 6, 2, 7), start: P(1, 1), goal: P(19, 11) }) },
    forest: { label: 'Forest (random discs)', build: () => ({ world: { x0: 0, y0: 0, x1: 20, y1: 12 }, obs: forestObs(20, 12, 45, 3, [P(1, 1), P(19, 11)]), start: P(1, 1), goal: P(19, 11) }) },
    narrow: { label: 'Narrow passage', build: () => ({ world: { x0: 0, y0: 0, x1: 20, y1: 12 }, obs: [R(9.5, 0, 10.5, 5.6), R(9.5, 6.6, 10.5, 12)], start: P(2, 9), goal: P(18, 3) }) },
    trap: { label: 'Bug trap', build: () => ({ world: { x0: 0, y0: 0, x1: 20, y1: 12 }, obs: [R(11, 2.5, 12, 9.5), R(6, 2.5, 12, 3.5), R(6, 8.5, 12, 9.5)], start: P(9, 6), goal: P(17.5, 6) }) },
    office: { label: 'Office rooms', build: () => ({ world: { x0: 0, y0: 0, x1: 20, y1: 12 }, obs: officeObs(), start: P(1, 10.5), goal: P(18.5, 1) }) },
    empty: { label: 'Empty', build: () => ({ world: { x0: 0, y0: 0, x1: 20, y1: 12 }, obs: [], start: P(2, 2), goal: P(18, 10) }) },
  },
  car: {
    street: { label: 'Parallel parking', build: () => ({ world: { x0: 0, y0: -1, x1: 30, y1: 12 }, obs: [R(0, -1, 30, 0.2), R(3, 0.2, 7.4, 2.2), R(8, 0.2, 12.4, 2.2), R(18.6, 0.2, 23, 2.2), R(23.6, 0.2, 28, 2.2), R(0, 10, 30, 12)], start: P(4, 6, 0), goal: P(14.2, 1.2, 0), res: 0.3 }) },
    lot: {
      label: 'Parking lot', build: () => {
        const obs = [];
        for (let i = 0; i < 7; i++) { const x = 10 + i * 5; if (i !== 4) obs.push(R(x, 24, x + 2.6, 30)); }
        obs.push(R(12, 10, 40, 14), D(6, 20, 1.5));
        return { world: { x0: 0, y0: 0, x1: 50, y1: 30 }, obs, start: P(4, 4, 0), goal: P(31.3, 26.2, PI / 2), res: 0.5 };
      },
    },
    garage: { label: 'Back into a garage', build: () => ({ world: { x0: 0, y0: 0, x1: 30, y1: 20 }, obs: [R(0, 0, 12.5, 7), R(15.5, 0, 30, 7), R(0, 16, 30, 20)], start: P(4, 11.5, 0), goal: P(14, 5.5, PI / 2), res: 0.3 }) },
    uturn: { label: 'U-turn in a corridor', build: () => ({ world: { x0: 0, y0: 0, x1: 30, y1: 10 }, obs: [R(0, 0, 30, 1.5), R(0, 8.5, 30, 10), R(22, 1.5, 30, 8.5)], start: P(6, 3.5, 0), goal: P(6, 6.5, PI), res: 0.3 }) },
    turns: { label: 'Narrow turns', build: () => ({ world: { x0: 0, y0: 0, x1: 36, y1: 24 }, obs: [R(10, 0, 12, 15), R(22, 9, 24, 24), D(30, 5, 1.5), D(5, 18, 1.8)], start: P(4, 4, PI / 2), goal: P(31, 18, -PI / 2), res: 0.4 }) },
    open: { label: 'Open field', build: () => ({ world: { x0: 0, y0: 0, x1: 30, y1: 20 }, obs: [], start: P(8, 10, 0), goal: P(16, 10, PI), res: 0.4 }) },
  },
  local: {
    plaza: { label: 'Plaza', build: () => ({ world: { x0: 0, y0: 0, x1: 20, y1: 12 }, obs: [R(5, 0, 6, 4), R(5, 8, 6, 12), R(12, 3, 13.2, 9), D(16.5, 2.5, 0.7), D(9, 6, 0.6)], start: P(1.5, 6, 0), goal: P(18.5, 9.5) }) },
    corridor: { label: 'Corridor', build: () => ({ world: { x0: 0, y0: 0, x1: 24, y1: 8 }, obs: [R(0, 0, 24, 2), R(0, 6, 24, 8), D(8, 2.6, 0.4), D(15, 5.4, 0.4)], start: P(1, 4, 0), goal: P(23, 4) }) },
    office: { label: 'Office rooms', build: () => ({ world: { x0: 0, y0: 0, x1: 20, y1: 12 }, obs: officeObs(), start: P(1.5, 10.5, 0), goal: P(18.5, 1) }) },
    trap: { label: 'Bug trap', build: () => ({ world: { x0: 0, y0: 0, x1: 20, y1: 12 }, obs: [R(11, 2.5, 12, 9.5), R(6, 2.5, 12, 3.5), R(6, 8.5, 12, 9.5)], start: P(8.5, 6, 0), goal: P(17.5, 6), people: 0 }) },
  },
  multi: {
    open: { label: 'Open floor', build: () => ({ world: { x0: 0, y0: 0, x1: 14, y1: 14 }, obs: [] }) },
    pillar: { label: 'Pillar in the middle', build: () => ({ world: { x0: 0, y0: 0, x1: 14, y1: 14 }, obs: [D(7, 7, 1.2)] }) },
    door: { label: 'Doorway', build: () => ({ world: { x0: 0, y0: 0, x1: 16, y1: 12 }, obs: [R(7.6, 0, 8.4, 5.1), R(7.6, 6.9, 8.4, 12)] }) },
    warehouse: { label: 'Warehouse aisles', build: () => ({ world: { x0: 0, y0: 0, x1: 20, y1: 12 }, obs: [R(4, 2, 5, 10), R(8, 2, 9, 10), R(12, 2, 13, 10), R(16, 2, 17, 10)] }) },
    pillars: { label: 'Pillar grid', build: () => { const o = []; for (let i = 1; i < 4; i++) for (let j = 1; j < 4; j++) o.push(D(i * 3.5, j * 3.5, 0.5)); return { world: { x0: 0, y0: 0, x1: 14, y1: 14 }, obs: o }; } },
  },
  clean: {
    living: { label: 'Living room', build: () => ({ world: { x0: 0, y0: 0, x1: 10, y1: 8 }, obs: [R(0.5, 5.5, 3.5, 7.5), R(4.5, 2.8, 6.8, 4.4), D(8.3, 6.3, 0.5), D(2.2, 1.6, 0.35), R(7.5, 0, 10, 1.2)], start: P(0.6, 0.6), wps: [P(9.3, 7.3), P(5.6, 6.5), P(1.0, 4.6), P(5.6, 1.8), P(9.2, 3.0)] }) },
    office: { label: 'Office rooms', build: () => ({ world: { x0: 0, y0: 0, x1: 20, y1: 12 }, obs: officeObs(), start: P(0.6, 0.6), wps: [P(2, 10.5), P(6.5, 10.5), P(10, 10.5), P(14, 10.5), P(18.5, 10.5), P(18.5, 1), P(14, 6), P(10, 2), P(5, 3.5)] }) },
    warehouse: { label: 'Warehouse aisles', build: () => ({ world: { x0: 0, y0: 0, x1: 20, y1: 12 }, obs: [R(3.5, 0, 4.7, 8), R(7, 4, 8.2, 12), R(10.5, 0, 11.7, 8), R(14, 4, 15.2, 12)], start: P(1, 1), wps: [P(2.5, 10.5), P(6, 1), P(9.5, 11), P(13, 1), P(17.5, 11), P(18.5, 1)] }) },
    empty: { label: 'Empty room', build: () => ({ world: { x0: 0, y0: 0, x1: 10, y1: 8 }, obs: [], start: P(0.6, 0.6), wps: [P(9, 7), P(2, 6), P(8, 2), P(5, 4)] }) },
  },
  arm: {
    pillar: { label: 'Pillar between pick and place', build: () => ({ world: { x0: -2.6, y0: -0.6, x1: 2.6, y1: 2.6 }, obs: [R(-0.25, 1.35, 0.25, 2.6), R(-2.6, -0.6, 2.6, -0.3), D(1.05, 1.45, 0.18)], pick: P(1.7, 0.3), place: P(-1.6, 0.6) }) },
    shelf: { label: 'Shelf and box', build: () => ({ world: { x0: -2.6, y0: -0.6, x1: 2.6, y1: 2.6 }, obs: [R(-2.6, -0.6, 2.6, -0.3), R(0.9, 0.95, 2.6, 1.05), R(-2.0, -0.3, -1.0, 0.7), D(0, 1.9, 0.2)], pick: P(1.75, 0.45), place: P(-1.5, 1.0) }) },
    clutter: { label: 'Cluttered cell', build: () => ({ world: { x0: -2.6, y0: -0.6, x1: 2.6, y1: 2.6 }, obs: [R(-2.6, -0.6, 2.6, -0.3), D(0.9, 1.15, 0.18), D(-0.7, 1.45, 0.22), D(1.6, 0.95, 0.14), D(-1.3, 0.35, 0.18), D(0.2, 2.05, 0.2), D(-1.9, 1.6, 0.15)], pick: P(1.95, 0.25), place: P(-2.0, 0.8) }) },
    bar: { label: 'Under a low bar', build: () => ({ world: { x0: -2.6, y0: -0.6, x1: 2.6, y1: 2.6 }, obs: [R(-2.6, -0.6, 2.6, -0.3), R(-2.6, 0.95, -0.55, 1.08), R(0.55, 0.0, 0.8, 1.2)], pick: P(1.35, 1.55), place: P(-1.8, 0.4) }) },
  },
};

// ------------------------------------------------------------------ task state
let task = 'path', tool = 'move';
let sc = null;            // current scene (environment instance, edited in place)
const keep = {};          // edited scenes per task:env
const choice = {};        // chosen method / environment per task
const method = () => +$('method').value;

function syncMap() {
  W.map_reset(world.x0, world.y0, world.x1, world.y1);
  for (const o of sc.obs) {
    if (o.k === 'rect') W.map_add_rect(o.x0, o.y0, o.x1, o.y1); else W.map_add_circle(o.x, o.y, o.r);
  }
}
function loadScene(fresh = false) {
  const key = task + ':' + $('env').value;
  if (fresh || !keep[key]) keep[key] = ENVS[task][$('env').value].build();
  sc = keep[key];
  world = sc.world; fit(); syncMap();
  T().enter();
}

// ------------------------------------------------------------------ PATH task
const pathT = {
  label: 'Path planning',
  methods: [
    ['Dijkstra', 'Uniform-cost search over the 8-connected grid: optimal, but expands everything closer than the goal.'],
    ['A*', 'Dijkstra guided by the admissible octile-distance heuristic: same optimal cost, far fewer expansions.'],
    ['Weighted A*', 'A* with the heuristic inflated by w: faster, at most w times the optimal cost.'],
    ['Greedy best-first', 'Expands whatever looks closest to the goal (w → ∞). Very fast, paths can be poor.'],
    ['Theta*', 'Any-angle A*: a node may take any ancestor in line of sight as parent, so paths are not tied to 45° moves.'],
    ['RRT', 'Rapidly-exploring random tree: grows towards random samples. Finds a path quickly; not optimal.'],
    ['RRT*', 'RRT with parent choice and rewiring: keeps shortening the path as iterations grow (asymptotically optimal).'],
    ['RRT-Connect', 'Two trees grown from start and goal that greedily try to connect. Very fast for single queries.'],
    ['PRM', 'Probabilistic roadmap: random free samples linked to nearby neighbours, then a graph search.'],
  ],
  res: null, animStart: 0, animDur: 0,
  enter() { this.syncUi(); this.plan(true); },
  isGrid(a = method()) { return a < 5; },
  syncUi() {
    const a = method(), g = this.isGrid(a);
    document.querySelectorAll('.grid-only').forEach(e => e.classList.toggle('hidden', !g));
    document.querySelectorAll('.samp-only').forEach(e => e.classList.toggle('hidden', g));
    document.querySelectorAll('.w-only').forEach(e => e.classList.toggle('hidden', a !== 2));
  },
  run(a) {
    const t0 = performance.now();
    const ok = W.plan_point(a, sc.start.x, sc.start.y, sc.goal.x, sc.goal.y, +$('radius').value,
      +$('res').value, +$('iters').value, +$('seed').value, +$('wgt').value);
    return { ok, a, ms: performance.now() - t0 };
  },
  plan(animate = false) {
    const r = this.run(method());
    this.res = { ...r, path: buf(0), cells: buf(1), edges: buf(2), st: buf(3), post: buf(4) };
    const speed = +$('anim').value;
    this.animDur = animate && speed > 0 ? 3200 / speed : 0;
    this.animStart = performance.now();
    this.stats();
  },
  stats() {
    const r = this.res; if (!r) return;
    const name = this.methods[r.a][0];
    if (!r.ok) { stats(`${name}: no path ✗  (${r.ms.toFixed(1)} ms)\n${this.isGrid(r.a) ? 'goal unreachable for this robot radius' : 'try more iterations or another seed'}`); return; }
    const [cost, n, nodes, post] = r.st;
    stats(this.isGrid(r.a)
      ? `${name}: ${cost.toFixed(2)} m\nexpanded ${n} cells · ${r.ms.toFixed(1)} ms\nline-of-sight pruned: ${post.toFixed(2)} m`
      : `${name}: ${cost.toFixed(2)} m\n${r.a === 8 ? `${nodes} roadmap nodes` : `${n} iterations · ${nodes} nodes`} · ${r.ms.toFixed(1)} ms\nshortcut-smoothed: ${post.toFixed(2)} m`);
  },
  compare() {
    const rows = ['method          length   work      time'];
    for (let a = 0; a < this.methods.length; a++) {
      const r = this.run(a), st = buf(3);
      const work = this.isGrid(a) ? `${st[1]} exp` : `${st[2]} nodes`;
      rows.push(`${this.methods[a][0].padEnd(16)}${r.ok ? (st[0].toFixed(2) + ' m').padStart(8) : '     — '} ${work.padStart(10)} ${(r.ms.toFixed(1) + ' ms').padStart(9)}`);
    }
    const cur = this.run(method());
    this.res = { ...cur, path: buf(0), cells: buf(1), edges: buf(2), st: buf(3), post: buf(4) };
    this.animDur = 0;
    stats(rows.join('\n'), true);
  },
  draw(now) {
    clearCanvas(); drawObstacles(sc.obs, +$('radius').value);
    const r = this.res;
    if (r) {
      const t = this.animDur ? Math.min(1, (now - this.animStart) / this.animDur) : 1;
      const nc = r.cells.length / 2, shown = Math.floor(nc * t), cs = +$('res').value * view.s;
      for (let i = 0; i < shown; i++) {
        const k = i / Math.max(1, nc);
        ctx.fillStyle = `rgba(${253 - 40 * k | 0},${186 - 60 * k | 0},${116 + 40 * k | 0},0.55)`;
        ctx.fillRect(X(r.cells[2 * i]) - cs / 2, Y(r.cells[2 * i + 1]) - cs / 2, cs, cs);
      }
      edges(r.edges, C.tree, Math.floor(r.edges.length / 4 * t));
      if (t >= 1 && r.ok) {
        polyline(r.post, 2, C.post, 2.5, [6, 5]);
        polyline(r.path, 2, C.path, 3.5);
      }
    }
    marker(sc.start, C.start, 'S'); marker(sc.goal, C.goal, 'G');
  },
  handles() { return [sc.start, sc.goal]; },
  onDrag() {
    const a = method();
    if (a < 5 || ((a === 5 || a === 7) && +$('iters').value <= 4000)) this.plan(false); else this.res = null;
  },
  onDrop() { this.plan(true); },
  onEdit() { this.plan(true); },
  help: `<b>Drag S / G</b> to move start and goal; grid planners update live.<br><b>Box / Disc</b>: drag on the map to add an obstacle. <b>Erase</b>: click one.<br>The shaded band is the robot radius the planner keeps clear. <b>Compare all methods</b> runs every planner on the same map.`,
  legend: [[C.path, 'planned path'], [C.post, 'pruned / shortcut path'], ['rgb(253,186,116)', 'expanded cells (grid search)'], ['rgb(148,163,184)', 'search tree / roadmap']],
};

// ------------------------------------------------------------------ CAR task
const carT = {
  label: 'Car parking',
  methods: [
    ['Hybrid A* (forward only)', 'Lattice search over (x, y, heading) with arc motion primitives and Dubins shots to the goal. The car never reverses.'],
    ['Hybrid A* + reversing', 'Hybrid A* that may also drive backwards, with Reeds-Shepp shots: needed for parallel parking and garages.'],
    ['Dubins curve', 'Shortest forward path with a minimum turning radius (≤ 3 arcs / lines). Ignores obstacles: red ghosts collide.'],
    ['Reeds-Shepp curve', 'Shortest path when the car may also reverse. Ignores obstacles: red ghosts collide.'],
  ],
  res: null, t0: 0, explDur: 900, driveDur: 0,
  enter() { this.plan(); },
  run(m) {
    const t0 = performance.now();
    const ok = W.plan_car(m, sc.start.x, sc.start.y, sc.start.th, sc.goal.x, sc.goal.y, sc.goal.th, +$('turnR').value, sc.res || 0.4);
    return { ok, m, ms: performance.now() - t0 };
  },
  plan() {
    const r = this.run(method());
    this.res = { ...r, poses: buf(0), expl: buf(1), hits: buf(2), st: buf(3) };
    this.t0 = performance.now();
    this.explDur = r.m < 2 ? 900 : 0;
    this.driveDur = r.ok ? Math.max(2500, this.res.st[0] * 260) : 0;
    const name = this.methods[r.m][0];
    if (r.ok) {
      const [len, n, cusps, hits] = this.res.st;
      stats(`${name}: ${len.toFixed(1)} m, ${cusps} direction change${cusps === 1 ? '' : 's'}\n` +
        (r.m < 2 ? `expanded ${n} nodes · ${r.ms.toFixed(0)} ms` : hits ? `✗ collides at ${hits} sampled poses (curves ignore obstacles)` : `collision-free ✓ · ${r.ms.toFixed(1)} ms`));
    } else {
      const free = W.car_free(sc.start.x, sc.start.y, sc.start.th) && W.car_free(sc.goal.x, sc.goal.y, sc.goal.th);
      stats(!free ? `start or goal pose is in collision ✗` : `${name}: no path found ✗ (${r.ms.toFixed(0)} ms)\n${r.m === 0 ? 'try "Hybrid A* + reversing" or a smaller turn radius' : 'try a smaller turn radius'}`);
    }
  },
  compare() {
    const rows = ['method                    length  cusps   time'];
    for (let m = 0; m < this.methods.length; m++) {
      const r = this.run(m), st = buf(3);
      const note = !r.ok ? '     no path' : `${(st[0].toFixed(1) + ' m').padStart(7)} ${String(st[2]).padStart(5)} ${(r.ms.toFixed(0) + ' ms').padStart(7)}${st[3] ? ' (hits)' : ''}`;
      rows.push(this.methods[m][0].padEnd(25) + note);
    }
    stats(rows.join('\n'), true);
    const r = this.run(method());
    this.res = { ...r, poses: buf(0), expl: buf(1), hits: buf(2), st: buf(3) };
  },
  replay() { this.t0 = performance.now() - this.explDur; },
  poseAt(i) { const p = this.res.poses; return { x: p[4 * i], y: p[4 * i + 1], th: p[4 * i + 2], d: p[4 * i + 3] }; },
  draw(now) {
    clearCanvas(); drawObstacles(sc.obs);
    const r = this.res;
    for (const [p, c] of [[sc.start, C.start], [sc.goal, C.goal]]) car(p, W.car_free(p.x, p.y, p.th) ? c : '#888', 0.35);
    if (r) {
      const te = this.explDur ? Math.min(1, (now - this.t0) / this.explDur) : 1;
      const ne = r.expl.length / 2, show = Math.floor(ne * te);
      ctx.fillStyle = 'rgba(234,140,60,0.35)';
      for (let i = 0; i < show; i++) ctx.fillRect(X(r.expl[2 * i]) - 1.5, Y(r.expl[2 * i + 1]) - 1.5, 3, 3);
      if (r.ok && te >= 1) {
        const n = r.poses.length / 4;
        for (let i = 1; i < n; i++) {
          const a = this.poseAt(i - 1), b = this.poseAt(i);
          ctx.strokeStyle = b.d < 0 ? C.rev : C.path; ctx.lineWidth = 3; ctx.lineCap = 'round';
          ctx.beginPath(); ctx.moveTo(X(a.x), Y(a.y)); ctx.lineTo(X(b.x), Y(b.y)); ctx.stroke();
        }
        for (let i = 0; i < r.hits.length; i += 9) car({ x: r.hits[i], y: r.hits[i + 1], th: r.hits[i + 2] }, C.hit, 0.18);
        let acc = 0;
        for (let i = 1; i < n; i++) {
          const a = this.poseAt(i - 1), b = this.poseAt(i); acc += hypot(b.x - a.x, b.y - a.y);
          if (acc > 3.5) { acc = 0; car(b, b.d < 0 ? C.rev : C.path, 0.1); }
        }
        const td = (now - this.t0 - this.explDur) / this.driveDur;
        const k = Math.min(n - 1, Math.max(0, Math.floor(Math.min(1, td) * (n - 1))));
        const p = this.poseAt(k);
        car(p, p.d < 0 ? C.rev : C.path, 1);
      }
    }
    for (const [p, c, l] of [[sc.start, C.start, 'S'], [sc.goal, C.goal, 'G']]) {
      const h = this.knob(p);
      ctx.strokeStyle = c; ctx.lineWidth = 2; ctx.setLineDash([3, 3]);
      ctx.beginPath(); ctx.moveTo(X(p.x), Y(p.y)); ctx.lineTo(X(h.x), Y(h.y)); ctx.stroke(); ctx.setLineDash([]);
      ctx.beginPath(); ctx.arc(X(h.x), Y(h.y), 7, 0, 2 * PI); ctx.fillStyle = '#fff'; ctx.fill(); ctx.strokeStyle = c; ctx.lineWidth = 2.5; ctx.stroke();
      marker(p, c, l);
    }
  },
  knob(p) { const L = Math.max(5.0, 60 / view.s); return { x: p.x + L * Math.cos(p.th), y: p.y + L * Math.sin(p.th), rot: p }; },
  handles() { return [sc.start, sc.goal, this.knob(sc.start), this.knob(sc.goal)]; },
  onDrag() { if (method() >= 2) this.plan(); else { this.res = null; stats('release to plan…'); } },
  onDrop() { this.plan(); },
  onEdit() { this.plan(); },
  help: `<b>Drag S / G</b> to move the car, <b>drag the white knob</b> to turn it. Grey = pose in collision.<br>Orange dots: poses Hybrid A* explored. <span style="color:#dc2626">Red</span> segments are driven in reverse.`,
  legend: [[C.path, 'forward'], [C.rev, 'reverse / collision'], ['rgb(234,140,60)', 'explored primitives']],
};

// ------------------------------------------------------------------ LOCAL task (DWA)
const localT = {
  label: 'DWA + people',
  methods: [
    ['DWA straight to the goal', 'Dynamic Window Approach only: samples (v, ω) reachable within one control period, rolls each out for 2 s and scores heading, clearance, speed and goal distance. Purely reactive: it can get stuck in dead ends.'],
    ['A* global + DWA local', 'A* plans a global path on the static map; DWA tracks a carrot 1.5 m ahead on it and dodges people. Escapes traps that pure DWA cannot.'],
  ],
  paused: false, last: null, status: 0,
  enter() {
    if (sc.people !== undefined && !this.touchedPeople) { $('people').value = sc.people; $('people').dispatchEvent(new Event('input')); }
    this.reset();
  },
  setGoal(keepTrail = false) { W.dwa_set_goal(sc.goal.x, sc.goal.y, method(), keepTrail ? 1 : 0); },
  reset() {
    W.dwa_init(sc.start.x, sc.start.y, sc.start.th);
    this.setGoal();
    this.people();
    this.step();
  },
  people() {
    W.dwa_clear_movers();
    seedRng = (Math.random() * 1e6) | 0;
    const n = +$('people').value;
    for (let i = 0, tries = 0; i < n && tries < 800; tries++) {
      const x = lerp(world.x0 + 1, world.x1 - 1, rand()), y = lerp(world.y0 + 1, world.y1 - 1, rand());
      if (!W.map_is_free(x, y, 0.5) || hypot(x - sc.start.x, y - sc.start.y) < 2.5) continue;
      const a = rand() * 2 * PI, v = 0.4 + 0.5 * rand();
      W.dwa_add_mover(x, y, v * Math.cos(a), v * Math.sin(a), 0.3); i++;
    }
  },
  step() {
    this.status = W.dwa_step();
    const v = buf(0)[3];
    this.still = this.status === 0 || this.status === 3 ? (Math.abs(v) < 0.02 ? (this.still || 0) + 1 : 0) : 0;
    this.last = { robot: buf(0), roll: buf(1), people: buf(2), trail: buf(3), global: buf(4) };
  },
  draw() {
    if (!this.paused) for (let i = 0; i < +$('dwaSpeed').value; i++) this.step();
    clearCanvas(); drawObstacles(sc.obs, 0.3);
    const L = this.last; if (!L) return;
    const [x, y, th, v, w, gx, gy, clr, cx, cy] = L.robot;
    polyline(L.global, 2, C.global, 3, [8, 6]);
    polyline(L.trail, 2, 'rgba(37,99,235,0.6)', 2);
    for (let i = 0; i < L.people.length; i += 3) disc(L.people[i], L.people[i + 1], L.people[i + 2], C.people, '#fff', 1.5);
    polyline(L.roll, 2, C.roll, 2.5, [4, 4]);
    marker({ x: gx, y: gy }, C.goal, 'G');
    if (method() === 1 && L.global.length) disc(cx, cy, 0.08, C.roll);
    robotDisc(x, y, th, 0.3, C.path);
    const s = this.still > 30 ? 'stuck in a local minimum ✗ — try "A* global + DWA local"' : ['driving', 'arrived ✓ — click the map for a new goal', 'blocked: no safe command ✗', 'no global path; driving straight'][this.status];
    stats(`${s}\nv = ${v.toFixed(2)} m/s · ω = ${w.toFixed(2)} rad/s\nclearance ${Math.max(0, clr).toFixed(2)} m`);
  },
  handles() { return []; },
  onClick(p) { sc.goal = { x: p.x, y: p.y }; this.setGoal(); },
  onEdit() { this.setGoal(true); },
  onMethod() { this.reset(); },
  help: `<b>Click</b> the map to send the robot somewhere. Orange discs walk at constant velocity; DWA checks every rollout step against their predicted positions.<br>Try the <b>Bug trap</b> with both methods. Obstacles drawn while it drives trigger a replan.`,
  legend: [[C.path, 'robot & trail'], [C.roll, 'chosen rollout (2 s) / carrot'], [C.global, 'global A* path'], [C.people, 'people']],
};

// ------------------------------------------------------------------ MULTI task
const multiT = {
  label: 'Multi-robot',
  methods: [
    ['RVO (decentralised)', 'Each robot picks, from a fan of candidate velocities, the one closest to its preferred velocity while avoiding the reciprocal velocity obstacle of each neighbour. No shared plan; reactive.'],
    ['Prioritized A* (centralised)', 'Robots are planned one after another with space-time A* on a 0.4 m grid; each plan reserves its cells and edges so later robots wait or detour. Collision-free on the grid by construction.'],
  ],
  paused: false, ag: null, minGap: Infinity, trails: [], done: 0, t: 0,
  plans: null, T: 0, k: 0, sg: null,
  enter() { this.restart(); },
  restart(newSeed = true) {
    if (newSeed || !this.seed) this.seed = (Math.random() * 1e6) | 0;
    W.crowd_scenario(+$('crowdN').value, +$('crowdScen').value, this.seed);
    this.sg = buf(0);
    this.trails = []; this.minGap = Infinity; this.t = 0; this.done = 0;
    this.start(this.sg);
  },
  start(sg) {
    const n = sg.length / 4;
    if (method() === 0) {
      this.failed = false; setInput(sg); W.crowd_init(n); this.plans = null; this.step(0);
    } else {
      setInput(sg);
      const t0 = performance.now();
      const ok = W.prio_plan(n, 0.4, 8);
      this.attempts = buf(3)[0];
      this.ms = performance.now() - t0;
      if (!ok) { this.plans = null; this.ag = this.fromSg(sg); this.failed = true; return; }
      this.failed = false;
      const b = buf(0); this.T = b[0]; this.plans = b.slice(1); this.k = 0; this.n = n;
      this.ag = this.prioAgents(0);
    }
  },
  fromSg(sg) { const a = []; for (let i = 0; i < sg.length; i += 4) a.push(sg[i], sg[i + 1], 0, 0, sg[i + 2], sg[i + 3], 0.3); return a; },
  prioPos(i, k) {
    const T = this.T, k0 = Math.min(T - 1, Math.floor(k)), k1 = Math.min(T - 1, k0 + 1), u = k - Math.floor(k);
    const o = i * T * 2;
    return { x: lerp(this.plans[o + 2 * k0], this.plans[o + 2 * k1], u), y: lerp(this.plans[o + 2 * k0 + 1], this.plans[o + 2 * k1 + 1], u),
      vx: this.plans[o + 2 * k1] - this.plans[o + 2 * k0], vy: this.plans[o + 2 * k1 + 1] - this.plans[o + 2 * k0 + 1] };
  },
  prioAgents(k) {
    const a = [];
    for (let i = 0; i < this.n; i++) {
      const p = this.prioPos(i, k), o = i * this.T * 2 + 2 * (this.T - 1);
      a.push(p.x, p.y, p.vx * 2, p.vy * 2, this.plans[o], this.plans[o + 1], 0.3);
    }
    return a;
  },
  gapOf(a) {
    let g = Infinity; const n = a.length / 7;
    for (let i = 0; i < n; i++) for (let j = i + 1; j < n; j++) g = Math.min(g, hypot(a[7 * i] - a[7 * j], a[7 * i + 1] - a[7 * j + 1]) - 0.6);
    return g;
  },
  step(k) {
    if (this.plans) {
      this.k = Math.min(this.T - 1, this.k + k * 0.05 / 0.4); // one 0.4 m cell per 0.4 s
      this.ag = this.prioAgents(this.k);
      this.done = this.k >= this.T - 1 ? 1 : 0;
      if (k) { this.t += k * 0.05; this.minGap = Math.min(this.minGap, this.gapOf(this.ag)); }
    } else if (method() === 0) {
      this.done = W.crowd_step(k); this.ag = buf(0);
      if (k) { this.minGap = Math.min(this.minGap, buf(3)[0]); this.t += k * 0.05; }
    } else return;
    const n = this.ag.length / 7;
    for (let i = 0; i < n; i++) {
      (this.trails[i] ||= []).push(this.ag[7 * i], this.ag[7 * i + 1]);
      if (this.trails[i].length > 300) this.trails[i].splice(0, 2);
    }
  },
  draw() {
    if (!this.paused && !this.done) this.step(+$('crowdSpeed').value);
    clearCanvas(); drawObstacles(sc.obs);
    const a = this.ag; if (!a) return;
    const n = a.length / 7;
    if (this.plans) for (let i = 0; i < n; i++) {
      const pts = this.plans.slice(i * this.T * 2, (i + 1) * this.T * 2);
      polyline(pts, 2, `hsla(${(360 * i / n) | 0},70%,50%,0.18)`, 1.5, [3, 4]);
    }
    for (let i = 0; i < n; i++) {
      const hue = (360 * i / n) | 0, o = 7 * i;
      polyline(this.trails[i] || [], 2, `hsla(${hue},70%,50%,0.35)`, 2);
      ctx.strokeStyle = `hsla(${hue},70%,45%,0.8)`; ctx.lineWidth = 1.5; ctx.beginPath();
      ctx.moveTo(X(a[o + 4]) - 4, Y(a[o + 5]) - 4); ctx.lineTo(X(a[o + 4]) + 4, Y(a[o + 5]) + 4);
      ctx.moveTo(X(a[o + 4]) + 4, Y(a[o + 5]) - 4); ctx.lineTo(X(a[o + 4]) - 4, Y(a[o + 5]) + 4); ctx.stroke();
    }
    for (let i = 0; i < n; i++) {
      const hue = (360 * i / n) | 0, o = 7 * i;
      disc(a[o], a[o + 1], 0.3, `hsl(${hue},70%,50%)`, '#fff', 1.5);
      ctx.strokeStyle = '#fff'; ctx.lineWidth = 2; ctx.beginPath();
      ctx.moveTo(X(a[o]), Y(a[o + 1])); ctx.lineTo(X(a[o] + a[o + 2] * 0.3), Y(a[o + 1] + a[o + 3] * 0.3)); ctx.stroke();
    }
    if (this.failed) { stats(`Prioritized A*: no plan ✗ (${this.attempts} priority orders tried)\nsome robot is boxed in by higher-priority reservations`); return; }
    const extra = this.plans ? `\nplanned in ${this.ms.toFixed(0)} ms · makespan ${this.T - 1} steps${this.attempts > 1 ? ` · priority order #${this.attempts}` : ''}` : '';
    stats(`${n} robots · t = ${this.t.toFixed(1)} s ${this.done ? '· all arrived ✓' : ''}\nsmallest gap so far: ${isFinite(this.minGap) ? this.minGap.toFixed(3) + ' m' : '—'}${this.minGap < -1e-6 ? ' (contact!)' : ''}${extra}`);
  },
  handles() { return []; },
  onClick(p) {
    const a = this.ag; if (!a) return;
    const n = a.length / 7;
    if (method() === 0 && !this.plans) { W.crowd_gather(p.x, p.y); this.done = 0; return; }
    const pos = []; for (let i = 0; i < n; i++) pos.push(a[7 * i], a[7 * i + 1]);
    setInput(pos); W.gather_goals(n, p.x, p.y);
    const g = buf(0), sg = [];
    for (let i = 0; i < n; i++) sg.push(pos[2 * i], pos[2 * i + 1], g[2 * i], g[2 * i + 1]);
    this.t = 0; this.minGap = Infinity; this.done = 0;
    this.start(sg);
  },
  onEdit() { if (method() === 1) this.restart(false); },
  onMethod() { this.restart(false); },
  help: `<b>Click</b> the map to call every robot to that spot (prioritized A* replans from where they are).<br>Change the scenario, robot count and environment, and compare how the decentralised and centralised methods behave in the <b>Doorway</b>.`,
  legend: [['hsl(200,70%,50%)', 'robot (white line = velocity)'], ['hsla(200,70%,50%,0.4)', 'trail; × = goal; dashed = plan']],
};

// ------------------------------------------------------------------ CLEAN task (coverage, patrol)
const cleanT = {
  label: 'Cleaning & patrol',
  methods: [
    ['Boustrophedon coverage', 'Back-and-forth sweeps spaced one tool width apart over all reachable free space, linked by A* transfers (cleaning, mowing, inspection).'],
    ['Patrol: nearest neighbour + 2-opt', 'Orders the waypoints by nearest neighbour, then improves the tour with 2-opt swaps over A* path costs.'],
    ['Patrol: visit in click order', 'Baseline: visits the waypoints in the order they were placed, A* between each pair.'],
  ],
  res: null, t0: 0, dur: 0,
  enter() { this.syncUi(); this.plan(); },
  syncUi() {
    const cov = method() === 0;
    document.querySelectorAll('.cov-only').forEach(e => e.classList.toggle('hidden', !cov));
    document.querySelectorAll('.tour-only').forEach(e => e.classList.toggle('hidden', cov));
  },
  plan() {
    const m = method(), r = +$('cRadius').value;
    const t0 = performance.now();
    let ok;
    if (m === 0) ok = W.plan_coverage(sc.start.x, sc.start.y, r, +$('tool').value);
    else {
      setInput(sc.wps.flatMap(p => [p.x, p.y]));
      ok = sc.wps.length ? W.plan_patrol(m - 1, sc.start.x, sc.start.y, r, $('closed').checked ? 1 : 0, sc.wps.length) : 0;
    }
    const ms = performance.now() - t0;
    this.res = ok ? { m, path: buf(0), aux: buf(1), st: buf(3) } : null;
    this.t0 = performance.now();
    if (!ok) { stats(m === 0 ? 'no coverage plan ✗' : sc.wps.length ? 'a waypoint is unreachable ✗' : 'click the map to add waypoints'); return; }
    const len = pathLen(this.res.path);
    this.dur = len / (0.4 * +$('cSpeed').value) * 1000;
    if (m === 0) { const [l, sweeps, ratio] = this.res.st; stats(`${sweeps} sweeps · ${l.toFixed(1)} m path\ncovers ${(ratio * 100).toFixed(1)}% of reachable free space\n${ms.toFixed(0)} ms`); }
    else {
      const order = Array.from(this.res.aux, i => i + 1).join(' → ');
      stats(`${this.methods[m][0].replace('Patrol: ', '')}: ${this.res.st[0].toFixed(1)} m\norder: S → ${order}${$('closed').checked ? ' → S' : ''}\n${ms.toFixed(0)} ms`);
    }
  },
  draw(now) {
    if (this.res && $('cSpeed')) this.dur = pathLen(this.res.path) / (0.4 * +$('cSpeed').value) * 1000;
    clearCanvas(); drawObstacles(sc.obs, +$('cRadius').value);
    const r = this.res, m = method();
    if (r) {
      const t = ((now - this.t0) % (this.dur + 1500)) / this.dur;
      const pos = along(r.path, Math.min(1, t));
      if (m === 0) {
        // cleaned swath up to the robot, then the remaining plan
        const tool = +$('tool').value * view.s;
        ctx.lineCap = 'round'; ctx.lineJoin = 'round';
        const n = r.path.length / 2;
        for (let i = 1; i < n; i++) {
          if (!r.aux[i]) continue; // sweeping[i]: the segment ending at point i is a sweep
          ctx.strokeStyle = i <= pos.i ? 'rgba(34,197,94,0.28)' : 'rgba(37,99,235,0.06)'; ctx.lineWidth = tool;
          ctx.beginPath(); ctx.moveTo(X(r.path[2 * i - 2]), Y(r.path[2 * i - 1]));
          const end = i === pos.i + 1 ? [pos.x, pos.y] : [r.path[2 * i], r.path[2 * i + 1]];
          if (i > pos.i + 1) { ctx.lineTo(X(r.path[2 * i]), Y(r.path[2 * i + 1])); } else ctx.lineTo(X(end[0]), Y(end[1]));
          ctx.stroke();
        }
        for (let i = 1; i < n; i++) {
          ctx.strokeStyle = r.aux[i] ? 'rgba(37,99,235,0.55)' : 'rgba(220,38,38,0.6)';
          ctx.lineWidth = 1.2; ctx.setLineDash(r.aux[i] ? [] : [4, 3]);
          ctx.beginPath(); ctx.moveTo(X(r.path[2 * i - 2]), Y(r.path[2 * i - 1])); ctx.lineTo(X(r.path[2 * i]), Y(r.path[2 * i + 1])); ctx.stroke();
        }
        ctx.setLineDash([]);
      } else {
        polyline(r.path, 2, 'rgba(37,99,235,0.35)', 3);
        polyline(r.path, 2, C.path, 3.5, [], pos.i + 1);
      }
      robotDisc(pos.x, pos.y, pos.th, +$('cRadius').value, C.path);
    }
    if (m > 0) sc.wps.forEach((p, i) => marker(p, '#7c3aed', String(i + 1)));
    marker(sc.start, C.start, 'S');
  },
  handles() { return method() > 0 ? [sc.start, ...sc.wps] : [sc.start]; },
  onClick(p) { if (method() > 0) { sc.wps.push({ x: p.x, y: p.y }); this.plan(); } },
  onErase(p) {
    if (method() === 0) return false;
    const i = sc.wps.findIndex(q => hypot(q.x - p.x, q.y - p.y) < 14 / view.s);
    if (i < 0) return false;
    sc.wps.splice(i, 1); this.plan(); return true;
  },
  onDrop() { this.plan(); },
  onEdit() { this.plan(); },
  onMethod() { this.syncUi(); this.plan(); },
  help: `<b>Coverage</b>: drag S, change the tool width or draw furniture; green is the area cleaned so far, red dashes are transfers.<br><b>Patrol</b>: click to add waypoints, drag them, Erase removes one. Compare the two patrol methods on the same waypoints.`,
  legend: [['rgba(34,197,94,0.6)', 'cleaned swath'], [C.path, 'sweeps / tour'], ['rgba(220,38,38,0.7)', 'transfer between sweeps'], ['#7c3aed', 'patrol waypoints']],
};

// ------------------------------------------------------------------ ARM task
const LINKS = { 2: [1.4, 1.0], 3: [1.0, 0.8, 0.6], 4: [0.8, 0.6, 0.5, 0.45] };
const armT = {
  label: 'Robot arm',
  methods: [
    ['RRT', 'Random tree in joint space. Dots show where the end effector is at each tree node.'],
    ['RRT*', 'RRT with rewiring: shorter joint-space motions as iterations grow.'],
    ['RRT-Connect', 'Two joint-space trees that try to connect: the usual choice for arms.'],
    ['PRM', 'Roadmap of random collision-free arm configurations, then a graph search.'],
  ],
  res: null, t0: 0, dur: 0, ikA: null, ikB: null,
  enter() { this.setup(); this.plan(); },
  setup() {
    const L = LINKS[$('links').value];
    setInput([0, 0, 2.9, ...L]); W.arm_set();
    this.L = L;
  },
  fk(q) {
    const pts = [0, 0]; let a = 0, x = 0, y = 0;
    for (let i = 0; i < q.length; i++) { a += q[i]; x += this.L[i] * Math.cos(a); y += this.L[i] * Math.sin(a); pts.push(x, y); }
    return pts;
  },
  run(a) {
    const t0 = performance.now();
    const st = W.arm_plan(a, sc.pick.x, sc.pick.y, sc.place.x, sc.place.y, +$('armIters').value, +$('armSeed').value);
    return { st, a, ms: performance.now() - t0 };
  },
  plan() {
    const r = this.run(method());
    const dof = this.L.length, ends = buf(4);
    this.res = { ...r, path: buf(0), raw: buf(1), edges: buf(2), stats: buf(3), qa: ends.slice(0, dof), qb: ends.slice(dof) };
    this.ikA = this.ikB = null;
    this.t0 = performance.now();
    const name = this.methods[r.a][0];
    if (r.st === 2 || r.st === 3) { stats(`${r.st === 2 ? 'pick' : 'place'} point unreachable without collision ✗\n(move P / D or change the links)`); return; }
    const [, raw, smooth, it, nodes] = this.res.stats;
    if (r.st !== 1) { stats(`${name}: no path ✗ · ${nodes} nodes · ${r.ms.toFixed(0)} ms\ntry more iterations`); return; }
    const wps = this.res.path.length / dof;
    let len = 0; for (let i = 1; i < wps; i++) { let d = 0; for (let j = 0; j < dof; j++) d += (this.res.path[i * dof + j] - this.res.path[(i - 1) * dof + j]) ** 2; len += Math.sqrt(d); }
    this.dur = Math.max(1500, len * 900);
    stats(`${name}: joint path ${raw.toFixed(2)} rad → ${smooth.toFixed(2)} rad smoothed\n${r.a === 3 ? '' : it + ' iterations · '}${nodes} nodes · ${r.ms.toFixed(0)} ms`);
  },
  compare() {
    const rows = ['method        joint path   nodes     time'];
    for (let a = 0; a < this.methods.length; a++) {
      const r = this.run(a), st = buf(3);
      rows.push(`${this.methods[a][0].padEnd(13)}${r.st === 1 ? (st[2].toFixed(2) + ' rad').padStart(11) : '    no path'} ${String(st[4] | 0).padStart(7)} ${(r.ms.toFixed(0) + ' ms').padStart(8)}`);
    }
    this.plan();
    stats(rows.join('\n'), true);
  },
  qAt(t) {
    const P = this.res.path, dof = this.L.length, n = P.length / dof;
    if (n < 2) return Array.from(P.slice(0, dof));
    const f = Math.max(0, Math.min(1, t)) * (n - 1), i = Math.min(n - 2, Math.floor(f)), u = f - i;
    return Array.from({ length: dof }, (_, j) => lerp(P[i * dof + j], P[(i + 1) * dof + j], u));
  },
  drawArm(q, color, alpha = 1, width = 9) {
    const pts = this.fk(q);
    ctx.save(); ctx.globalAlpha = alpha;
    polyline(pts, 2, color, width);
    for (let i = 0; i < pts.length; i += 2) disc(pts[i], pts[i + 1], 0.045, '#1d2433');
    ctx.restore();
    return pts;
  },
  draw(now) {
    clearCanvas(); drawObstacles(sc.obs);
    // reach circle
    const reach = this.L.reduce((a, b) => a + b, 0);
    ctx.strokeStyle = 'rgba(37,99,235,0.15)'; ctx.setLineDash([5, 5]); ctx.lineWidth = 1.5;
    ctx.beginPath(); ctx.arc(X(0), Y(0), reach * view.s, 0, 2 * PI); ctx.stroke(); ctx.setLineDash([]);
    ctx.fillStyle = '#1d2433'; ctx.fillRect(X(-0.2), Y(0), 0.4 * view.s, 0.3 * view.s);
    const r = this.res;
    if (r && r.edges.length) {
      ctx.strokeStyle = 'rgba(100,116,139,0.22)'; edges(r.edges, 'rgba(100,116,139,0.22)');
    }
    if (this.ikA) this.drawArm(this.ikA, C.start, 0.35);
    if (this.ikB) this.drawArm(this.ikB, C.goal, 0.35);
    if (r && r.st === 1) {
      this.drawArm(r.qa, C.start, 0.25); this.drawArm(r.qb, C.goal, 0.25);
      // end-effector trace
      const tr = []; for (let k = 0; k <= 60; k++) { const p = this.fk(this.qAt(k / 60)); tr.push(p[p.length - 2], p[p.length - 1]); }
      polyline(tr, 2, 'rgba(220,38,38,0.6)', 2, [4, 3]);
      const t = ((now - this.t0) % (this.dur * 2 + 1600)) / this.dur;
      const tt = t <= 1 ? t : t <= 1.4 ? 1 : t <= 2.4 ? 2.4 - t : 0;
      const pts = this.drawArm(this.qAt(tt), C.path);
      // carried part
      const holding = t > 0 && t < 1.4;
      const part = holding && t > 0 ? { x: pts[pts.length - 2], y: pts[pts.length - 1] } : t >= 1.4 && t < 2.4 ? sc.place : sc.pick;
      ctx.fillStyle = '#f59e0b'; ctx.fillRect(X(part.x - 0.1), Y(part.y + 0.08), 0.2 * view.s, 0.16 * view.s);
    }
    marker(sc.pick, C.start, 'P'); marker(sc.place, C.goal, 'D');
  },
  handles() { return [sc.pick, sc.place]; },
  onDrag(h) {
    this.res = null;
    const ok = W.arm_ik(h.x, h.y, 1);
    const q = ok ? Array.from(buf(0)) : null;
    if (h === sc.pick) this.ikA = q; else this.ikB = q;
    stats(ok ? 'release to plan…' : 'no collision-free IK here ✗');
  },
  onDrop() { this.plan(); },
  onEdit() { this.plan(); },
  help: `<b>Drag P</b> (pick) and <b>D</b> (place). The planner finds collision-free inverse kinematics for both, then searches the arm's <i>joint space</i>; grey lines join end-effector positions of tree nodes.<br>Draw boxes or discs to block the way, or change the number of links.`,
  legend: [[C.path, 'arm'], [C.start, 'pick configuration'], [C.goal, 'place configuration'], ['rgba(220,38,38,0.7)', 'end-effector path']],
};

const TASKS = { path: pathT, car: carT, local: localT, multi: multiT, clean: cleanT, arm: armT };
const DEFAULT_METHOD = { path: 1, car: 1, local: 0, multi: 0, clean: 0, arm: 2 };
const T = () => TASKS[task];

// ------------------------------------------------------------------ pointer interaction
let drag = null;
function hitHandle(w) {
  let best = null, bd = 14 / view.s;
  for (const h of T().handles()) { const d = hypot(h.x - w.x, h.y - w.y); if (d < bd) { bd = d; best = h; } }
  return best;
}
const pt = e => { const r = cv.getBoundingClientRect(); return toWorld(e.clientX - r.left, e.clientY - r.top); };
cv.addEventListener('pointerdown', e => {
  const w = pt(e);
  cv.setPointerCapture(e.pointerId);
  if (tool === 'erase') {
    if (T().onErase?.(w)) return;
    const i = sc.obs.findLastIndex(o => o.k === 'rect' ? w.x >= o.x0 && w.x <= o.x1 && w.y >= o.y0 && w.y <= o.y1 : hypot(w.x - o.x, w.y - o.y) <= o.r);
    if (i >= 0) { sc.obs.splice(i, 1); syncMap(); T().onEdit(); }
    return;
  }
  if (tool === 'rect' || tool === 'circle') {
    const o = tool === 'rect' ? { k: 'rect', x0: w.x, y0: w.y, x1: w.x, y1: w.y } : D(w.x, w.y, 0.05);
    sc.obs.push(o); drag = { obs: o, from: w };
    return;
  }
  const h = hitHandle(w);
  if (h) { drag = { handle: h }; return; }
  if (w.x >= world.x0 && w.x <= world.x1 && w.y >= world.y0 && w.y <= world.y1) T().onClick?.(w);
});
cv.addEventListener('pointermove', e => {
  const w = pt(e);
  if (!drag) {
    cv.style.cursor = tool === 'move' ? (hitHandle(w) ? 'grab' : (T().onClick ? 'crosshair' : 'default')) : 'crosshair';
    return;
  }
  const cx = Math.min(world.x1, Math.max(world.x0, w.x)), cy = Math.min(world.y1, Math.max(world.y0, w.y));
  if (drag.obs) {
    const o = drag.obs;
    if (o.k === 'rect') { o.x0 = Math.min(drag.from.x, cx); o.x1 = Math.max(drag.from.x, cx); o.y0 = Math.min(drag.from.y, cy); o.y1 = Math.max(drag.from.y, cy); }
    else o.r = Math.max(0.05, hypot(cx - o.x, cy - o.y));
  } else if (drag.handle.rot) {
    const p = drag.handle.rot; p.th = Math.atan2(w.y - p.y, w.x - p.x);
    T().onDrag?.(p);
  } else {
    drag.handle.x = cx; drag.handle.y = cy;
    T().onDrag?.(drag.handle);
  }
});
const endDrag = () => {
  if (!drag) return;
  if (drag.obs) {
    const o = drag.obs, span = world.x1 - world.x0;
    const tiny = o.k === 'rect' ? (o.x1 - o.x0) < span / 300 || (o.y1 - o.y0) < span / 300 : o.r < span / 300;
    if (tiny) {
      sc.obs.pop();
      if (o.k === 'rect') toast('drag to draw a box');
      else { o.r = span / 40; sc.obs.push(o); }
    }
    syncMap(); T().onEdit();
  } else T().onDrop?.(drag.handle);
  drag = null;
};
cv.addEventListener('pointerup', endDrag);
cv.addEventListener('pointercancel', endDrag);

// ------------------------------------------------------------------ UI wiring
const nav = $('tabs');
for (const [k, t] of Object.entries(TASKS)) {
  const b = document.createElement('button'); b.textContent = t.label; b.dataset.task = k;
  b.onclick = () => setTask(k); nav.appendChild(b);
}
function fillSelect(sel, entries, value) {
  sel.innerHTML = entries.map(([v, l]) => `<option value="${v}">${l}</option>`).join('');
  sel.value = value;
}
function showAbout() { $('about').textContent = T().methods[method()][1]; }
function setTask(k) {
  task = k;
  const t = T(), ch = (choice[k] ||= { method: DEFAULT_METHOD[k], env: Object.keys(ENVS[k])[0] });
  nav.querySelectorAll('button').forEach(b => b.classList.toggle('on', b.dataset.task === k));
  document.querySelectorAll('aside section').forEach(s => s.classList.toggle('hidden', s.dataset.for !== k));
  fillSelect($('method'), t.methods.map((m, i) => [i, m[0]]), ch.method);
  fillSelect($('env'), Object.entries(ENVS[k]).map(([v, e]) => [v, e.label]), ch.env);
  $('help').innerHTML = t.help;
  $('legend').innerHTML = t.legend.map(([c, l]) => `<span class="sw" style="background:${c}"></span><span>${l}</span>`).join('');
  showAbout();
  history.replaceState(null, '', `#${k}/${ch.env}/${ch.method}`);
  loadScene();
}
$('method').onchange = () => {
  choice[task].method = method(); showAbout();
  history.replaceState(null, '', `#${task}/${choice[task].env}/${choice[task].method}`);
  if (T().onMethod) T().onMethod(); else T().enter();
};
$('env').onchange = () => {
  choice[task].env = $('env').value;
  history.replaceState(null, '', `#${task}/${choice[task].env}/${choice[task].method}`);
  loadScene();
};
document.querySelectorAll('#tools button').forEach(b => b.onclick = () => {
  tool = b.dataset.tool;
  document.querySelectorAll('#tools button').forEach(x => x.classList.toggle('on', x === b));
});
$('clearMap').onclick = () => {
  const fixed = task === 'car' && $('env').value === 'street' ? sc.obs.filter(o => o.k === 'rect' && (o.x1 - o.x0) >= 29)
    : task === 'arm' ? sc.obs.filter(o => o.k === 'rect' && o.y1 <= -0.29) : [];
  sc.obs = fixed; syncMap(); T().onEdit();
};
$('resetMap').onclick = () => loadScene(true);

bindRange('radius', v => v.toFixed(2)); bindRange('res', v => v.toFixed(2)); bindRange('wgt', v => v.toFixed(1));
bindRange('iters'); bindRange('seed'); bindRange('anim', v => v ? v : 'off');
for (const id of ['radius', 'res', 'iters', 'seed', 'wgt']) $(id).addEventListener('change', () => pathT.plan(true));
$('plan').onclick = () => pathT.plan(true);
$('compare').onclick = () => pathT.compare();

bindRange('turnR', v => v.toFixed(1) + ' m');
$('turnR').addEventListener('change', () => carT.plan());
$('planCar').onclick = () => carT.plan();
$('replayCar').onclick = () => carT.replay();
$('compareCar').onclick = () => carT.compare();

bindRange('people'); bindRange('dwaSpeed', v => v + '×');
$('people').addEventListener('change', () => { localT.touchedPeople = true; localT.people(); });
$('dwaPause').onclick = e => { localT.paused = !localT.paused; e.target.textContent = localT.paused ? 'Resume' : 'Pause'; };
$('dwaReset').onclick = () => localT.reset();
$('dwaShuffle').onclick = () => localT.people();

bindRange('crowdN'); bindRange('crowdSpeed', v => v + '×');
$('crowdStart').onclick = () => multiT.restart();
$('crowdScen').onchange = () => multiT.restart();
$('crowdN').addEventListener('change', () => multiT.restart());
$('crowdPause').onclick = e => { multiT.paused = !multiT.paused; e.target.textContent = multiT.paused ? 'Resume' : 'Pause'; };

bindRange('cRadius', v => v.toFixed(2)); bindRange('tool', v => v.toFixed(2)); bindRange('cSpeed', v => v + '×');
for (const id of ['cRadius', 'tool']) $(id).addEventListener('change', () => cleanT.plan());
$('closed').onchange = () => cleanT.plan();
$('planClean').onclick = () => cleanT.plan();
$('clearWp').onclick = () => { sc.wps = []; cleanT.plan(); };
$('randWp').onclick = () => {
  seedRng = (Math.random() * 1e6) | 0; sc.wps = [];
  const r = +$('cRadius').value + 0.1;
  for (let tries = 0; sc.wps.length < 8 && tries < 2000; tries++) {
    const x = lerp(world.x0 + 0.5, world.x1 - 0.5, rand()), y = lerp(world.y0 + 0.5, world.y1 - 0.5, rand());
    if (W.map_is_free(x, y, r) && sc.wps.every(p => hypot(p.x - x, p.y - y) > 1.5)) sc.wps.push({ x, y });
  }
  cleanT.plan();
};

bindRange('armIters'); bindRange('armSeed');
$('links').onchange = () => armT.enter();
for (const id of ['armIters', 'armSeed']) $(id).addEventListener('change', () => armT.plan());
$('planArm').onclick = () => armT.plan();
$('replayArm').onclick = () => { armT.t0 = performance.now(); };
$('compareArm').onclick = () => armT.compare();

new ResizeObserver(() => fit()).observe($('stage'));
function frame(now) { T().draw(now); requestAnimationFrame(frame); }

// deep link: #task/env/method
const OLD = { dwa: 'local', crowd: 'multi' }; // links from the first version of the page
let [hTask, hEnv, hMethod] = location.hash.slice(1).split('/');
hTask = OLD[hTask] || hTask;
if (TASKS[hTask]) {
  choice[hTask] = { method: hMethod === undefined ? DEFAULT_METHOD[hTask] : Math.min(TASKS[hTask].methods.length - 1, Math.max(0, +hMethod || 0)), env: ENVS[hTask][hEnv] ? hEnv : Object.keys(ENVS[hTask])[0] };
  setTask(hTask);
} else setTask('path');
requestAnimationFrame(frame);
