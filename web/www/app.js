// robo-planning playground: canvas UI over the WebAssembly bindings in ../src/lib.rs.

// ------------------------------------------------------------------ wasm
import { runner } from './planners.js';
const wasmUrl = 'robo_planning_web.wasm';
const wasmModule = await WebAssembly.compileStreaming(fetch(wasmUrl))
  .catch(async () => WebAssembly.compile(await (await fetch(wasmUrl)).arrayBuffer()));
// the main thread keeps its own instance for the per-frame simulations (DWA,
// crowds) and quick queries; heavy planning runs in the worker pool below
const W = (await WebAssembly.instantiate(wasmModule, {})).exports;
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
// One view per panel; most tasks use one panel, the multi-robot task one per method.
let view = { s: 1, ox: 0, oy: 0, w: 0, h: 0, px: 0, py: 0 }, panels = [view];
let world = { x0: 0, y0: 0, x1: 20, y1: 12 }, dpr = 1;
let panelCount = () => 1; // set per task
function fit() {
  dpr = window.devicePixelRatio || 1;
  const r = cv.getBoundingClientRect();
  cv.width = Math.round(r.width * dpr); cv.height = Math.round(r.height * dpr);
  const k = Math.max(1, panelCount());
  const ww = world.x1 - world.x0, wh = world.y1 - world.y0, pad = 16;
  // side by side or stacked, whichever gives the larger map
  const sSide = Math.min((r.width / k - 2 * pad) / ww, (r.height - 2 * pad - 22) / wh);
  const sStack = Math.min((r.width - 2 * pad) / ww, (r.height / k - 2 * pad - 22) / wh);
  const side = sSide >= sStack;
  panels = [];
  for (let i = 0; i < k; i++) {
    const pw = side ? r.width / k : r.width, ph = side ? r.height : r.height / k;
    const px = side ? i * pw : 0, py = side ? 0 : i * ph;
    const top = k > 1 ? 22 : 0;
    const s = side ? sSide : sStack;
    panels.push({ s, ox: px + (pw - s * ww) / 2, oy: py + top + (ph - top - s * wh) / 2, px, py, w: pw, h: ph });
  }
  view = panels[0];
}
const X = x => view.ox + (x - world.x0) * view.s;
const Y = y => view.oy + (world.y1 - y) * view.s;
const toWorld = (px, py) => ({ x: world.x0 + (px - view.ox) / view.s, y: world.y1 - (py - view.oy) / view.s });
const panelAt = (px, py) => Math.max(0, panels.findIndex(v => px >= v.px && px < v.px + v.w && py >= v.py && py < v.py + v.h));

function clearCanvas(bg = true) {
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  if (bg) { ctx.fillStyle = '#f4f3ef'; ctx.fillRect(0, 0, cv.width, cv.height); }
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
const U = (o, hid) => ({ ...o, hid });
const P = (x, y, th = 0) => ({ x, y, th });
// 3D scenes: boxes, spheres and tool targets (position + tool axis; default pointing down)
const B = (x0, y0, z0, x1, y1, z1) => ({ k: 'box', min: [x0, y0, z0], max: [x1, y1, z1] });
const S3 = (x, y, z, r) => ({ k: 'sph', c: [x, y, z], r });
const T3 = (x, y, z, dir = [0, 0, -1]) => ({ x, y, z, dir });
const dynScene = (obs3, pick, place) => ({ world: { x0: -1, y0: -1, x1: 1, y1: 1 }, obs: [], obs3, pick, place });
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
  // unattended fleet: chargers, robots with their goals, battery capacity [Wh];
  // obstacles made by U() are not on the floor plan (1 lidar sees it, 2 glass)
  ops: {
    floor: { label: 'Warehouse: blocked aisle + glass', build: () => ({ world: { x0: 0, y0: 0, x1: 20, y1: 12 }, cap: 120,
      obs: [R(6, 2.2, 7, 9.8), R(8.4, 2.2, 9.4, 9.8), R(10.8, 2.2, 11.8, 9.8), R(13.2, 2.2, 14.2, 9.8), R(0, 10.2, 3, 12), D(3.2, 6, 0.5), U(R(9.4, 6.2, 10.8, 7), 1), U(R(16.6, 0, 16.8, 5), 2)],
      chargers: [P(0.45, 3, PI), P(0.45, 7, PI), P(0.45, 1, PI)],
      robots: [
        { ...P(2, 3), soc: 0.6, goals: [P(18.5, 10.5), P(18.5, 1.2), P(10.1, 9), P(4.5, 1)] },
        { ...P(2, 7), soc: 1, goals: [P(12.5, 10.8), P(10.1, 3), P(18.5, 2.5), P(4.5, 9)] },
        { ...P(2, 1), soc: 0.8, goals: [P(7.7, 5), P(12.5, 5), P(15.5, 8)] },
      ] }) },
    far: { label: 'Long haul: far from the charger', build: () => ({ world: { x0: 0, y0: 0, x1: 24, y1: 12 }, cap: 120,
      obs: [R(5, 0, 6, 9.5), R(10, 2.5, 11, 12), R(15, 0, 16, 9.5), R(19.5, 4, 20.5, 8)],
      chargers: [P(0.45, 2, PI), P(0.45, 4.5, PI), P(0.45, 7, PI)],
      robots: [
        { ...P(2.5, 2), soc: 1, goals: [P(22.5, 1.5), P(8, 6), P(22.5, 10.5), P(3, 10.5)] },
        { ...P(2.5, 4.5), soc: 0.9, goals: [P(13, 6), P(17.7, 1.5), P(8, 1.5)] },
        { ...P(2.5, 7), soc: 0.8, goals: [P(8, 10.8), P(13, 1.2)] },
      ] }) },
    shared: { label: 'One shared charger', build: () => ({ world: { x0: 0, y0: 0, x1: 20, y1: 12 }, cap: 120, n: 3,
      obs: [R(7, 2.4, 8, 9.6), R(11, 2.4, 12, 9.6), R(15, 2.4, 16, 9.6), R(0, 10.2, 3, 12)],
      chargers: [P(0.45, 5, PI)],
      robots: [
        { ...P(3, 2), soc: 0.6, goals: [P(18, 2), P(9.5, 6), P(18, 10.8), P(5, 10.8)] },
        { ...P(3, 5), soc: 0.5, goals: [P(13.5, 6), P(5, 1.2), P(9.5, 10.8)] },
        { ...P(3, 8), soc: 0.7, goals: [P(18, 8), P(13.5, 1.2), P(5, 8)] },
      ] }) },
    rush: { label: 'All jobs on one robot', build: () => ({ world: { x0: 0, y0: 0, x1: 20, y1: 12 }, cap: 120, n: 3,
      obs: [R(5, 2.4, 6, 9.6), R(9.5, 2.4, 10.5, 9.6), R(14, 2.4, 15, 9.6)],
      chargers: [P(0.45, 2.5, PI), P(0.45, 6, PI), P(0.45, 9.5, PI)],
      robots: [
        { ...P(2.5, 2.5), soc: 0.8, goals: [P(18, 10.8), P(7.7, 6), P(18, 1.2), P(12.2, 8), P(3.5, 10.8), P(12.2, 4), P(18, 6), P(7.7, 1.2), P(12.2, 10.8)] },
        { ...P(2.5, 6), soc: 0.25, goals: [] },
        { ...P(2.5, 9.5), soc: 1, goals: [] },
      ] }) },
    people: { label: 'People walking around', build: () => ({ world: { x0: 0, y0: 0, x1: 20, y1: 12 }, cap: 120, n: 3, people: 5,
      obs: [R(5, 2.4, 6, 9.6), R(9.5, 2.4, 10.5, 9.6), R(14, 2.4, 15, 9.6)],
      chargers: [P(0.45, 2.5, PI), P(0.45, 6, PI), P(0.45, 9.5, PI)],
      robots: [
        { ...P(2.5, 2.5), soc: 0.8, goals: [P(18, 1.2), P(12.2, 4), P(7.7, 8)] },
        { ...P(2.5, 6), soc: 0.7, goals: [P(12.2, 8), P(18, 6), P(3.5, 1.2)] },
        { ...P(2.5, 9.5), soc: 1, goals: [P(18, 10.8), P(7.7, 4), P(12.2, 10.8)] },
      ] }) },
    corridor: { label: 'One-lane corridor', build: () => ({ world: { x0: 0, y0: 0, x1: 20, y1: 10 }, cap: 120, n: 3,
      obs: [R(7, 0, 13, 4.4), R(7, 5.6, 13, 10)],
      chargers: [P(0.45, 1.5, PI), P(0.45, 8.5, PI), P(19.55, 5, 0)],
      robots: [
        { ...P(4, 3), soc: 1, goals: [P(16, 3), P(4, 5), P(16, 7.5)] },
        { ...P(16, 5), soc: 1, goals: [P(4, 7), P(17, 1.5), P(3, 3)] },
        { ...P(4, 8), soc: 1, goals: [P(17, 8.5), P(5, 1.5), P(15, 5)] },
      ] }) },
    office: { label: 'Office: closed doors', build: () => ({ world: { x0: 0, y0: 0, x1: 20, y1: 12 }, cap: 120,
      // the office with a second door out of the top left room
      obs: [R(0, 6, 3.5, 6.3), R(4.7, 6, 8.5, 6.3), R(8.2, 6.3, 8.5, 8.8), R(8.2, 10.2, 8.5, 12), R(8.2, 0, 8.5, 4.2), R(11.5, 0, 11.8, 3), R(11.5, 4.2, 11.8, 8.5), R(11.8, 8.2, 16, 8.5), R(17.2, 8.2, 20, 8.5), R(1.2, 1.2, 3.2, 2.4), R(13.5, 1.5, 15.5, 3.5), U(R(3.5, 6.05, 4.7, 6.25), 1), U(R(11.55, 3, 11.75, 4.2), 2)],
      chargers: [P(0.45, 11, PI), P(0.45, 9, PI), P(0.45, 7.2, PI)],
      robots: [
        { ...P(2, 11), soc: 0.7, goals: [P(2, 4.5), P(18.5, 10.5), P(6.5, 1.5)] },
        { ...P(2, 9), soc: 0.9, goals: [P(10, 1.5), P(14, 6), P(6.5, 11)] },
        { ...P(2, 7.2), soc: 0.8, goals: [P(6.5, 7.5), P(10, 10.5)] },
      ] }) },
  },
  clean: {
    living: { label: 'Living room', build: () => ({ world: { x0: 0, y0: 0, x1: 10, y1: 8 }, obs: [R(0.5, 5.5, 3.5, 7.5), R(4.5, 2.8, 6.8, 4.4), D(8.3, 6.3, 0.5), D(2.2, 1.6, 0.35), R(7.5, 0, 10, 1.2)], start: P(0.6, 0.6), wps: [P(9.3, 7.3), P(5.6, 6.5), P(1.0, 4.6), P(5.6, 1.8), P(9.2, 3.0)] }) },
    office: { label: 'Office rooms', build: () => ({ world: { x0: 0, y0: 0, x1: 20, y1: 12 }, obs: officeObs(), start: P(0.6, 0.6), wps: [P(2, 10.5), P(6.5, 10.5), P(10, 10.5), P(14, 10.5), P(18.5, 10.5), P(18.5, 1), P(14, 6), P(10, 2), P(5, 3.5)] }) },
    warehouse: { label: 'Warehouse aisles', build: () => ({ world: { x0: 0, y0: 0, x1: 20, y1: 12 }, obs: [R(3.5, 0, 4.7, 8), R(7, 4, 8.2, 12), R(10.5, 0, 11.7, 8), R(14, 4, 15.2, 12)], start: P(1, 1), wps: [P(2.5, 10.5), P(6, 1), P(9.5, 11), P(13, 1), P(17.5, 11), P(18.5, 1)] }) },
    empty: { label: 'Empty room', build: () => ({ world: { x0: 0, y0: 0, x1: 10, y1: 8 }, obs: [], start: P(0.6, 0.6), wps: [P(9, 7), P(2, 6), P(8, 2), P(5, 4)] }) },
  },
  dyn: {
    wall: { label: 'Over a wall', build: () => dynScene([B(0.25, -0.04, 0, 0.95, 0.04, 0.55)], T3(0.55, -0.35, 0.15), T3(0.55, 0.35, 0.15)) },
    shelf: {
      label: 'Table to shelf', build: () => dynScene([
        B(0.35, -0.8, 0, 0.85, -0.3, 0.3), // table
        B(-0.29, 0.55, 0.38, 0.39, 0.89, 0.42), B(-0.29, 0.55, 0.8, 0.39, 0.89, 0.84), // shelf boards
        B(-0.29, 0.55, 0, -0.25, 0.89, 0.84), B(0.35, 0.55, 0, 0.39, 0.89, 0.84), B(-0.29, 0.85, 0, 0.39, 0.89, 0.84),
      ], T3(0.6, -0.55, 0.42), T3(0.05, 0.7, 0.56, [0, 1, 0])),
    },
    window: {
      label: 'Through a window', build: () => dynScene([
        B(0.55, -0.7, 0, 0.6, -0.25, 1.0), B(0.55, 0.25, 0, 0.6, 0.7, 1.0), B(0.55, -0.25, 0, 0.6, 0.25, 0.28), B(0.55, -0.25, 0.75, 0.6, 0.25, 1.0),
      ], T3(0.25, -0.5, 0.1), T3(0.85, 0, 0.5, [1, 0, 0])),
    },
    swing: { label: 'Fast swing (open)', build: () => dynScene([], T3(0.65, -0.45, 0.15), T3(-0.5, 0.5, 0.35)) },
    clutter: {
      label: 'Between spheres', build: () => dynScene([S3(0.45, 0.0, 0.45, 0.16), S3(0.1, 0.5, 0.85, 0.12), S3(0.15, -0.45, 0.6, 0.12), B(0.5, -0.12, 0, 0.62, 0.1, 0.25)],
        T3(0.6, -0.4, 0.12), T3(0.5, 0.45, 0.12)),
    },
  },
  arm: {
    pillar: { label: 'Pillar between pick and place', build: () => ({ world: { x0: -2.6, y0: -0.6, x1: 2.6, y1: 2.6 }, obs: [R(-0.25, 1.35, 0.25, 2.6), R(-2.6, -0.6, 2.6, -0.3), D(1.05, 1.45, 0.18)], pick: P(1.7, 0.3), place: P(-1.6, 0.6) }) },
    shelf: { label: 'Shelf and box', build: () => ({ world: { x0: -2.6, y0: -0.6, x1: 2.6, y1: 2.6 }, obs: [R(-2.6, -0.6, 2.6, -0.3), R(0.9, 0.95, 2.6, 1.05), R(-2.0, -0.3, -1.0, 0.7), D(0, 1.9, 0.2)], pick: P(1.75, 0.45), place: P(-1.5, 1.0) }) },
    clutter: { label: 'Cluttered cell', build: () => ({ world: { x0: -2.6, y0: -0.6, x1: 2.6, y1: 2.6 }, obs: [R(-2.6, -0.6, 2.6, -0.3), D(0.9, 1.15, 0.18), D(-0.7, 1.45, 0.22), D(1.6, 0.95, 0.14), D(-1.3, 0.35, 0.18), D(0.2, 2.05, 0.2), D(-1.9, 1.6, 0.15)], pick: P(1.95, 0.25), place: P(-2.0, 0.8) }) },
    bar: { label: 'Under a low bar', build: () => ({ world: { x0: -2.6, y0: -0.6, x1: 2.6, y1: 2.6 }, obs: [R(-2.6, -0.6, 2.6, -0.3), R(-2.6, 0.95, -0.55, 1.08), R(0.55, 0.0, 0.8, 1.2)], pick: P(1.35, 1.55), place: P(-1.8, 0.4) }) },
  },
};

// ------------------------------------------------------------------ task state
// Every task runs all the methods ticked in the panel on the same course and
// draws them on top of each other in their own colour.
const MC = ['#2563eb', '#dc2626', '#16a34a', '#9333ea', '#ea580c', '#0891b2', '#db2777', '#65a30d', '#a16207'];
let task = 'path', tool = 'move';
let sc = null;            // current scene (environment instance, edited in place)
const keep = {};          // edited scenes per task:env
const choice = {};        // ticked methods, focused method and environment per task
const sel = () => choice[task].sel;
const focus = () => choice[task].focus;
const colorOf = m => MC[m % MC.length];

function syncMap() {
  W.map_reset(world.x0, world.y0, world.x1, world.y1);
  for (const o of sc.obs) {
    if (o.hid) continue; // not on the floor plan: the robots have to find it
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
// results table: one row per ticked method
function table(cols, rows) {
  const s = $('stats'); s.classList.remove('mono');
  s.innerHTML = `<table class="res"><tr><th></th>${cols.map(c => `<th>${c}</th>`).join('')}</tr>` +
    rows.map(r => `<tr class="${r.m === focus() ? 'focus' : ''}" data-m="${r.m}"><td><span class="dot" style="background:${colorOf(r.m)}"></span></td>${r.cells.map(c => `<td>${c}</td>`).join('')}</tr>`).join('') + '</table>' +
    (rows.note ? `<div class="note">${rows.note}</div>` : '') + (rows.extra || '');
  s.querySelectorAll('tr[data-m]').forEach(tr => tr.onclick = () => setFocus(+tr.dataset.m));
}
const best = (vals, lower = true) => { const f = vals.filter(v => v !== null && isFinite(v)); return f.length ? (lower ? Math.min(...f) : Math.max(...f)) : null; };
const fmt = (v, d, unit, b) => v === null || !isFinite(v) ? '—' : `${v === b ? '<b>' : ''}${v.toFixed(d)}${unit}${v === b ? '</b>' : ''}`;
// short method names for the table
const short = m => T().methods[m][2] || T().methods[m][0];

// race: robots move along their paths at the same speed, restarting when all have finished
const RACE_V = 5.0; // m/s of world distance at 1x
function raceT(now, start, lengths, speed = 1) {
  const longest = Math.max(1e-9, ...lengths);
  const dur = longest / (RACE_V * speed) * 1000;
  const t = (now - start) % (dur + 1500);
  return Math.min(t, dur) / 1000 * RACE_V * speed; // metres driven so far
}


// ------------------------------------------------------------------ worker pool
// Every ticked method is planned as its own job. Jobs run concurrently on a pool
// of Web Workers, each with its own wasm instance, so results come back as each
// method finishes. Only the newest request per method is kept: while dragging,
// a slow method skips stale positions instead of queueing them.
const THREADS = Math.min(8, Math.max(2, (navigator.hardwareConcurrency || 4) - 1));
const pool = {
  workers: [], limit: THREADS, wanted: new Map(), running: new Set(), local: null,
  init() {
    try {
      for (let i = 0; i < THREADS; i++) {
        const w = new Worker(new URL('worker.js', import.meta.url), { type: 'module' });
        w.ready = false; w.job = null;
        w.onmessage = e => {
          if (e.data.ready) { w.ready = true; this.pump(); return; }
          const j = w.job; w.job = null; this.running.delete(j.key);
          this.finish(j, e.data.result, e.data.ms, e.data.error);
        };
        w.onerror = e => { e.preventDefault?.(); this.fallback(); };
        w.postMessage({ module: wasmModule });
        this.workers.push(w);
      }
    } catch { this.fallback(); }
  },
  // no workers (old browser, file://): run the jobs one by one on the page
  fallback() {
    if (this.local) return;
    for (const w of this.workers) { if (w.job) this.wanted.set(w.job.key, w.job); w.terminate(); }
    this.workers = []; this.running.clear();
    this.local = runner(W);
    for (const b of [T().batch]) if (b) b.threads = 1;
    const el = document.getElementById('threads'); if (el) el.textContent = 'no Web Workers here: one after another';
    this.pump();
  },
  threads() { return this.local ? 1 : this.limit; },
  setLimit(n) { this.limit = n; this.pump(); },
  request(key, job, cb) {
    this.wanted.delete(key); // re-append: keys are served oldest first
    this.wanted.set(key, { key, job, cb });
    this.pump();
  },
  cancel(prefix) { for (const k of [...this.wanted.keys()]) if (k.startsWith(prefix)) this.wanted.delete(k); },
  finish(j, result, ms, error) {
    if (error) console.error('planner job failed:', error);
    j.cb(result, ms, !this.wanted.has(j.key) && !this.running.has(j.key));
    this.pump();
  },
  pump() {
    if (this.local) {
      if (this.busy || !this.wanted.size) return;
      this.busy = true;
      setTimeout(() => { // one job per macrotask keeps the page responsive
        this.busy = false;
        const [key, j] = this.wanted.entries().next().value; this.wanted.delete(key);
        const t0 = performance.now(); let r = null, err = null;
        try { r = this.local(j.job); } catch (e) { err = String(e); }
        this.finish(j, r, performance.now() - t0, err);
      }, 0);
      return;
    }
    const busy = this.workers.filter(w => w.job).length;
    let free = this.limit - busy;
    for (const w of this.workers) {
      if (free <= 0) break;
      if (!w.ready || w.job) continue;
      const next = [...this.wanted.values()].find(j => !this.running.has(j.key));
      if (!next) break;
      this.wanted.delete(next.key); this.running.add(next.key);
      w.job = next; w.postMessage(next.job); free--;
    }
  },
};
pool.init();

// Launch one job per method for task object t. done(m, result) stores a result;
// t.pend holds the methods still running and t.batch the timing of this round.
function launch(t, kind, ms, jobOf, done, reset = true) {
  const now = performance.now();
  if (reset) { t.res = {}; t.pend = {}; pool.cancel(kind + ':'); }
  t.batch = { t0: now, n: ms.length, done: 0, sum: 0, wall: null, threads: pool.threads() };
  const scene = sc, batch = t.batch;
  for (const m of ms) {
    t.pend[m] = now;
    pool.request(`${kind}:${m}`, { kind, m, world: sc.world, obs: sc.obs, ...jobOf(m) }, (r, cpu, latest) => {
      if (sc !== scene || !sel().includes(m) || TASKS[task] !== t) return;
      if (r) { r.ms = cpu; r.m = m; done(m, r); }
      if (latest) {
        delete t.pend[m];
        if (!r) t.res[m] = { m, ms: cpu, ok: 0, st: new Float64Array(4), failed: true };
        if (batch === t.batch) { batch.done++; batch.sum += cpu; if (batch.done === batch.n) batch.wall = performance.now() - batch.t0; }
      }
      t.stats();
    });
  }
  t.stats();
}
// table rows in tick order, with a running timer for methods still planning
function ordered(t, rowOf, ncols) {
  const out = [];
  for (const m of sel()) {
    if (t.res[m]) out.push(rowOf(t.res[m]));
    else if (t.pend?.[m] !== undefined) out.push({ m, cells: [short(m), `<span class="wait">⏳ ${((performance.now() - t.pend[m]) / 1000).toFixed(1)} s</span>`, ...Array(ncols - 2).fill('')] });
  }
  return out;
}
function timing(t) {
  const b = t.batch;
  if (!b || b.n < 2) return '';
  const th = `${b.threads} thread${b.threads > 1 ? 's' : ''}`;
  if (b.wall === null) return `<div class="note">⚡ ${b.n} jobs on ${th}…</div>`;
  return `<div class="note">⚡ ${b.n} methods on ${th}: wall ${b.wall.toFixed(0)} ms vs Σ compute ${b.sum.toFixed(0)} ms (×${(b.sum / Math.max(1, b.wall)).toFixed(1)})</div>`;
}

// ------------------------------------------------------------------ PATH task
const pathT = {
  label: 'Path planning',
  methods: [
    ['Dijkstra', 'Uniform-cost search over the 8-connected grid: optimal, but expands everything closer than the goal.'],
    ['A*', 'Dijkstra guided by the admissible octile-distance heuristic: same optimal cost, far fewer expansions.'],
    ['Weighted A*', 'A* with the heuristic inflated by w: faster, at most w times the optimal cost.', 'Weighted A*'],
    ['Greedy best-first', 'Expands whatever looks closest to the goal (w → ∞). Very fast, paths can be poor.', 'Greedy'],
    ['Theta*', 'Any-angle A*: a node may take any ancestor in line of sight as parent, so paths are not tied to 45° moves.'],
    ['RRT', 'Rapidly-exploring random tree: grows towards random samples. Finds a path quickly; not optimal.'],
    ['RRT*', 'RRT with parent choice and rewiring: keeps shortening the path as iterations grow (asymptotically optimal).'],
    ['RRT-Connect', 'Two trees grown from start and goal that greedily try to connect. Very fast for single queries.'],
    ['PRM', 'Probabilistic roadmap: random free samples linked to nearby neighbours, then a graph search.'],
  ],
  defaults: [1, 4, 6, 7],
  res: {}, pend: {}, animStart: 0, animDur: 0, raceStart: 0,
  enter() { this.syncUi(); this.plan(true); },
  isGrid(a) { return a < 5; },
  syncUi() {
    const s = sel();
    document.querySelectorAll('.grid-only').forEach(e => e.classList.toggle('hidden', !s.some(a => this.isGrid(a))));
    document.querySelectorAll('.samp-only').forEach(e => e.classList.toggle('hidden', !s.some(a => !this.isGrid(a))));
    document.querySelectorAll('.w-only').forEach(e => e.classList.toggle('hidden', !s.includes(2)));
  },
  plan(animate = false) {
    const speed = +$('anim').value;
    this.animate = animate && speed > 0;
    this.animDur = this.animate ? 2400 / speed : 0;
    this.animStart = this.raceStart = performance.now();
    const p = { start: { ...sc.start }, goal: { ...sc.goal }, radius: +$('radius').value, res: +$('res').value, iters: +$('iters').value, seed: +$('seed').value, w: +$('wgt').value };
    launch(this, 'path', sel(), () => p, (a, r) => {
      this.res[a] = r;
      // replay the search of the focused method when it arrives; restart the race
      const now = performance.now();
      if (a === focus()) this.animStart = now;
      this.raceStart = Math.max(now, this.animStart + this.animDur);
    }, !this.dragging);
  },
  stats() {
    const rows = sel().filter(a => this.res[a]).map(a => this.res[a]);
    const len = rows.map(r => r.ok ? r.st[0] : null), post = rows.map(r => r.ok ? r.st[3] : null);
    const bl = best(len), bp = best(post), bt = best(rows.map(r => r.ms));
    const out = ordered(this, r => ({
      m: r.m, cells: [short(r.m), r.ok ? fmt(r.st[0], 2, ' m', bl) : '<span class="bad">no path</span>', r.ok ? fmt(r.st[3], 2, ' m', bp) : '—',
        !r.ok && !r.st.length ? '—' : this.isGrid(r.m) ? `${r.st[1]} cells` : r.m === 8 ? `${r.st[2]} nodes` : `${r.st[1]} it`, fmt(r.ms, 1, ' ms', bt)],
    }), 5);
    out.extra = timing(this);
    out.note = 'Smoothed = line-of-sight pruning (grid) or shortcutting (sampling). Click a row to show its search.';
    table(['method', 'length', 'smoothed', 'work', 'time'], out);
  },
  draw(now) {
    clearCanvas(); drawObstacles(sc.obs, +$('radius').value);
    const f = this.res[focus()];
    const t = this.animDur ? Math.min(1, (now - this.animStart) / this.animDur) : 1;
    const racing = now >= this.raceStart;
    if (f) {
      const nc = f.cells.length / 2, shown = Math.floor(nc * t), cs = +$('res').value * view.s;
      for (let i = 0; i < shown; i++) {
        const k = i / Math.max(1, nc);
        ctx.fillStyle = `rgba(${253 - 40 * k | 0},${186 - 60 * k | 0},${116 + 40 * k | 0},0.5)`;
        ctx.fillRect(X(f.cells[2 * i]) - cs / 2, Y(f.cells[2 * i + 1]) - cs / 2, cs, cs);
      }
      edges(f.edges, C.tree, Math.floor(f.edges.length / 4 * t));
    }
    {
      const order = sel().filter(a => this.res[a]?.ok).sort((a, b) => (a === focus()) - (b === focus()));
      for (const a of order) if (a !== focus() || t >= 1) polyline(this.res[a].path, 2, colorOf(a), a === focus() ? 4 : 2.5, [], Infinity);
      // race along the paths at equal speed once every method has answered
      const lens = order.map(a => this.res[a].st[0]);
      if (!racing || Object.keys(this.pend).length) order.length = 0;
      const d = raceT(now, this.raceStart, lens);
      for (const a of order) {
        const r = this.res[a], p = along(r.path, Math.min(1, d / r.st[0]));
        robotDisc(p.x, p.y, p.th, Math.max(0.18, +$('radius').value), colorOf(a));
      }
    }
    marker(sc.start, C.start, 'S'); marker(sc.goal, C.goal, 'G');
  },
  handles() { return [sc.start, sc.goal]; },
  onDrag() {
    // every method follows the pointer, each on its own thread at its own pace
    this.dragging = true; this.plan(false);
  },
  onDrop() { this.dragging = false; this.plan(true); },
  onEdit() { this.plan(true); },
  onSelect() { this.syncUi(); this.plan(true); },
  help: `Tick several methods to run them on the <b>same course</b>; their robots then race along the paths at equal speed.<br><b>Drag S / G</b> to move start and goal. <b>Box / Disc</b>: drag to add an obstacle, <b>Erase</b>: click one.<br>The shaded band is the robot radius the planners keep clear.`,
  legend: [['rgb(253,186,116)', 'cells expanded by the focused method'], ['rgb(148,163,184)', 'tree / roadmap of the focused method']],
};

// ------------------------------------------------------------------ CAR task
const carT = {
  label: 'Car parking',
  methods: [
    ['Hybrid A* (forward only)', 'Lattice search over (x, y, heading) with arc motion primitives and Dubins shots to the goal. The car never reverses.', 'Hybrid A* fwd'],
    ['Hybrid A* + reversing', 'Hybrid A* that may also drive backwards, with Reeds-Shepp shots: needed for parallel parking and garages.', 'Hybrid A* +rev'],
    ['Dubins curve', 'Shortest forward path with a minimum turning radius (≤ 3 arcs / lines). Ignores obstacles: ghosts mark collisions.', 'Dubins'],
    ['Reeds-Shepp curve', 'Shortest path when the car may also reverse. Ignores obstacles: ghosts mark collisions.', 'Reeds-Shepp'],
  ],
  defaults: [0, 1, 3],
  res: {}, pend: {}, t0: 0, explDur: 0,
  enter() { this.plan(); },
  plan() {
    const p = { start: { ...sc.start }, goal: { ...sc.goal }, turnR: +$('turnR').value, xyRes: sc.res || 0.4 };
    this.t0 = performance.now(); this.explDur = 0;
    launch(this, 'car', sel(), () => p, (m, r) => {
      this.res[m] = r;
      // replay the focused search when it arrives, then all cars drive together
      if (m === focus() && !this.dragging) { this.t0 = performance.now(); this.explDur = m < 2 ? 900 : 0; }
      else if (!this.dragging) this.t0 = Math.max(this.t0, performance.now() - this.explDur);
    }, !this.dragging);
  },
  stats() {
    const rows = sel().filter(m => this.res[m]).map(m => this.res[m]);
    const ok = r => r.ok && !r.st[3];
    const bl = best(rows.map(r => ok(r) ? r.st[0] : null)), bc = best(rows.map(r => ok(r) ? r.st[2] : null));
    const free = W.car_free(sc.start.x, sc.start.y, sc.start.th) && W.car_free(sc.goal.x, sc.goal.y, sc.goal.th);
    const out = ordered(this, r => ({
      m: r.m, cells: [short(r.m),
        !r.ok ? '<span class="bad">no path</span>' : r.st[3] ? `<span class="bad">${r.st[0].toFixed(1)} m ✗</span>` : fmt(r.st[0], 1, ' m', bl),
        r.ok ? fmt(r.st[2], 0, '', bc) : '—', r.ok ? (r.st[3] ? '<span class="bad">hits ✗</span>' : '✓') : '—', `${r.ms.toFixed(0)} ms`],
    }), 5);
    out.extra = timing(this);
    out.note = !free ? '<span class="bad">start or goal pose is in collision</span>' : 'Cusps = changes of driving direction. Curves ignore obstacles; Hybrid A* plans around them.';
    table(['method', 'length', 'cusps', 'free', 'time'], out);
  },
  replay() { this.t0 = performance.now() - this.explDur; },
  draw(now) {
    clearCanvas(); drawObstacles(sc.obs);
    for (const [p, c] of [[sc.start, C.start], [sc.goal, C.goal]]) car(p, W.car_free(p.x, p.y, p.th) ? c : '#888', 0.3);
    const f = this.res[focus()];
    const te = this.explDur ? Math.min(1, (now - this.t0) / this.explDur) : 1;
    if (f) {
      const ne = f.expl.length / 2, show = Math.floor(ne * te);
      ctx.fillStyle = 'rgba(234,140,60,0.35)';
      for (let i = 0; i < show; i++) ctx.fillRect(X(f.expl[2 * i]) - 1.5, Y(f.expl[2 * i + 1]) - 1.5, 3, 3);
      for (let i = 0; i < f.hits.length; i += 9) car({ x: f.hits[i], y: f.hits[i + 1], th: f.hits[i + 2] }, colorOf(focus()), 0.15);
    }
    if (te < 1) { this.handlesDraw(); return; }
    const order = sel().filter(m => this.res[m]?.ok).sort((a, b) => (a === focus()) - (b === focus()));
    const waiting = Object.keys(this.pend).length > 0;
    for (const m of order) {
      const p = this.res[m].poses, n = p.length / 4;
      ctx.lineWidth = m === focus() ? 4 : 2.5; ctx.lineCap = 'round'; ctx.strokeStyle = colorOf(m);
      for (let i = 1; i < n; i++) {
        ctx.setLineDash(p[4 * i + 3] < 0 ? [5, 5] : []);
        ctx.beginPath(); ctx.moveTo(X(p[4 * i - 4]), Y(p[4 * i - 3])); ctx.lineTo(X(p[4 * i]), Y(p[4 * i + 1])); ctx.stroke();
      }
      ctx.setLineDash([]);
    }
    const d = waiting ? 0 : raceT(now, this.t0 + this.explDur, order.map(m => this.res[m].st[0]), 1.5);
    for (const m of order) {
      const r = this.res[m], p = r.poses, n = p.length / 4;
      // pose at arc length d
      let acc = 0, k = 0;
      for (k = 1; k < n && acc < d; k++) acc += hypot(p[4 * k] - p[4 * k - 4], p[4 * k + 1] - p[4 * k - 3]);
      k = Math.min(n - 1, k - 1);
      car({ x: p[4 * k], y: p[4 * k + 1], th: p[4 * k + 2] }, colorOf(m), m === focus() ? 0.95 : 0.7);
    }
    this.handlesDraw();
  },
  handlesDraw() {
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
  onDrag() { this.dragging = true; this.plan(); },
  onDrop() { this.dragging = false; this.plan(); },
  onEdit() { this.plan(); },
  onSelect() { this.plan(); },
  help: `Tick several methods to plan the <b>same manoeuvre</b>; the cars then drive their paths side by side. Dashed = reversing.<br><b>Drag S / G</b> to move the car, <b>drag the white knob</b> to turn it. Grey = pose in collision. Orange dots: poses the focused Hybrid A* explored.`,
  legend: [['rgb(234,140,60)', 'explored by the focused method'], ['#888', 'start / goal in collision']],
};

// ------------------------------------------------------------------ LOCAL task (DWA)
const localT = {
  label: 'DWA + people',
  methods: [
    ['DWA straight to the goal', 'Dynamic Window Approach only: samples (v, ω) reachable within one control period, rolls each out for 2 s and scores heading, clearance, speed and goal distance. Purely reactive: it can get stuck in dead ends.', 'DWA only'],
    ['A* global + DWA local', 'A* plans a global path on the static map; DWA tracks a carrot 1.5 m ahead on it and dodges people. Escapes traps that pure DWA cannot.', 'A* + DWA'],
  ],
  defaults: [0, 1],
  paused: false, robots: [], people: [],
  enter() {
    if (sc.people !== undefined && !this.touchedPeople) { $('people').value = sc.people; $('people').dispatchEvent(new Event('input')); }
    this.reset();
  },
  reset() {
    W.dwa_clear_robots();
    this.ids = sel().slice();
    for (const m of this.ids) W.dwa_add_robot(sc.start.x, sc.start.y, sc.start.th, m);
    this.track = this.ids.map(() => ({ t: 0, dist: 0, arrived: null, still: 0, last: null }));
    W.dwa_set_goal(sc.goal.x, sc.goal.y, 0);
    this.spawnPeople();
    this.read();
  },
  spawnPeople() {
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
  read() {
    this.robots = this.ids.map((m, i) => {
      const status = W.dwa_get(i);
      return { m, status, st: buf(0), roll: buf(1), trail: buf(3), global: buf(4) };
    });
    W.dwa_people(); this.people = buf(2);
  },
  step() {
    W.dwa_step();
    this.read();
    this.robots.forEach((r, i) => {
      const k = this.track[i], v = r.st[3];
      if (r.status === 1) { if (k.arrived === null && k.t > 0) k.arrived = k.t; return; }
      k.t += 0.1; k.dist += Math.abs(v) * 0.1;
      k.still = Math.abs(v) < 0.02 ? k.still + 1 : 0;
    });
  },
  draw() {
    if (!this.paused) for (let i = 0; i < +$('dwaSpeed').value; i++) this.step();
    clearCanvas(); drawObstacles(sc.obs, 0.3);
    const rs = this.robots.slice().sort((a, b) => (a.m === focus()) - (b.m === focus()));
    for (const r of rs) {
      const c = colorOf(r.m);
      polyline(r.global, 2, c + '55', 3, [8, 6]);
      polyline(r.trail, 2, c + 'aa', 2);
    }
    for (let i = 0; i < this.people.length; i += 3) disc(this.people[i], this.people[i + 1], this.people[i + 2], C.people, '#fff', 1.5);
    marker(sc.goal, C.goal, 'G');
    for (const r of rs) {
      const [x, y, th, , , , , , cx, cy] = r.st, c = colorOf(r.m);
      if (r.m === focus()) { polyline(r.roll, 2, c, 2.5, [4, 4]); if (r.global.length) disc(cx, cy, 0.08, c); }
      robotDisc(x, y, th, 0.3, c);
    }
    this.stats();
  },
  stats() {
    const names = ['driving', 'arrived ✓', 'blocked ✗', 'no global path'];
    const times = this.track.map(k => k.arrived);
    const bt = best(times);
    const out = this.robots.map((r, i) => {
      const k = this.track[i];
      const st = k.still > 30 && r.status !== 1 ? '<span class="bad">stuck ✗</span>' : r.status === 1 && k.t > 0 ? names[1] : r.status === 1 ? 'idle' : names[r.status];
      return { m: r.m, cells: [short(r.m), st, k.arrived !== null ? fmt(k.arrived, 1, ' s', bt) : `${k.t.toFixed(1)} s…`, `${k.dist.toFixed(1)} m`, `${Math.max(0, r.st[7]).toFixed(2)} m`] };
    });
    out.note = 'Both robots share the same people but not each other. <b>Click</b> the map for a new goal.';
    // update at most ~6 times a second to keep the table readable
    const now = performance.now();
    if (now - (this.lastTable || 0) > 160) { table(['method', 'state', 'time', 'driven', 'gap'], out); this.lastTable = now; }
  },
  handles() { return []; },
  onClick(p) {
    sc.goal = { x: p.x, y: p.y };
    W.dwa_set_goal(p.x, p.y, 0);
    this.track = this.ids.map(() => ({ t: 0, dist: 0, arrived: null, still: 0 }));
  },
  onEdit() { W.dwa_set_goal(sc.goal.x, sc.goal.y, 1); },
  onSelect() { this.reset(); },
  help: `Each ticked method drives its own robot from the same start through the <b>same crowd</b> (robots ignore each other). Try the <b>Bug trap</b>.<br><b>Click</b> the map to set a new goal for all robots. Dashed lines: the focused robot's 2 s rollout and the A* paths.`,
  legend: [[C.people, 'people (constant velocity, bounce off walls)']],
};

// ------------------------------------------------------------------ MULTI task
// One crowd simulation per ticked method, side by side on the same scenario.
const multiT = {
  label: 'Multi-robot',
  methods: [
    ['RVO (decentralised)', 'Each robot picks, from a fan of candidate velocities, the one closest to its preferred velocity while avoiding the reciprocal velocity obstacle of each neighbour. No shared plan; reactive.', 'RVO'],
    ['Prioritized A* (centralised)', 'Robots are planned one after another with space-time A* on a 0.4 m grid; each plan reserves its cells and edges so later robots wait or detour. Collision-free on the grid by construction. Random priority orders are tried if the first fails.', 'Prioritized A*'],
  ],
  defaults: [0, 1],
  paused: false, sims: {},
  panels() { return sel().length; },
  enter() { fit(); this.restart(); },
  restart(newSeed = true) {
    if (newSeed || !this.seed) this.seed = (Math.random() * 1e6) | 0;
    W.crowd_scenario(+$('crowdN').value, +$('crowdScen').value, this.seed);
    const sg = buf(0);
    this.start(Object.fromEntries(sel().map(m => [m, sg])), true);
  },
  // sgs: method -> start/goal list; fresh clears every sim first
  start(sgs, fresh) {
    if (fresh) this.sims = {};
    for (const [mk, sg] of Object.entries(sgs)) {
      const m = +mk;
      const s = { m, trails: [], minGap: Infinity, t: 0, done: 0, ag: null, sg };
      const n = sg.length / 4;
      if (m === 0) { setInput(sg); W.crowd_init(n); s.ag = this.rvoRead(); }
      else {
        setInput(sg);
        const t0 = performance.now(), ok = W.prio_plan(n, 0.4, 8);
        s.ms = performance.now() - t0; s.attempts = buf(3)[0];
        if (ok) { const b = buf(0); s.T = b[0]; s.plans = b.slice(1); s.k = 0; s.n = n; s.ag = this.prioAgents(s, 0); }
        else { s.failed = true; s.ag = []; for (let i = 0; i < sg.length; i += 4) s.ag.push(sg[i], sg[i + 1], 0, 0, sg[i + 2], sg[i + 3], 0.3); }
      }
      this.sims[m] = s;
    }
  },
  rvoRead(k = 0) { const done = W.crowd_step(k); const ag = buf(0); this.rvoGap = buf(3)[0]; this.rvoDone = done; return ag; },
  prioAgents(s, k) {
    const a = [], T = s.T, k0 = Math.min(T - 1, Math.floor(k)), k1 = Math.min(T - 1, k0 + 1), u = k - Math.floor(k);
    for (let i = 0; i < s.n; i++) {
      const o = i * T * 2;
      const x = lerp(s.plans[o + 2 * k0], s.plans[o + 2 * k1], u), y = lerp(s.plans[o + 2 * k0 + 1], s.plans[o + 2 * k1 + 1], u);
      const vx = (s.plans[o + 2 * k1] - s.plans[o + 2 * k0]) / 0.4, vy = (s.plans[o + 2 * k1 + 1] - s.plans[o + 2 * k0 + 1]) / 0.4;
      a.push(x, y, vx, vy, s.plans[o + 2 * (T - 1)], s.plans[o + 2 * (T - 1) + 1], 0.3);
    }
    return a;
  },
  gapOf(a) {
    let g = Infinity; const n = a.length / 7;
    for (let i = 0; i < n; i++) for (let j = i + 1; j < n; j++) g = Math.min(g, hypot(a[7 * i] - a[7 * j], a[7 * i + 1] - a[7 * j + 1]) - 0.6);
    return g;
  },
  step(k) {
    for (const s of Object.values(this.sims)) {
      if (s.done || s.failed) continue;
      if (s.m === 0) { s.ag = this.rvoRead(k); s.minGap = Math.min(s.minGap, this.rvoGap); s.done = this.rvoDone; }
      else { s.k = Math.min(s.T - 1, s.k + k * 0.05 / 0.4); s.ag = this.prioAgents(s, s.k); s.done = s.k >= s.T - 1 ? 1 : 0; s.minGap = Math.min(s.minGap, this.gapOf(s.ag)); }
      s.t += k * 0.05;
      const n = s.ag.length / 7;
      for (let i = 0; i < n; i++) {
        (s.trails[i] ||= []).push(s.ag[7 * i], s.ag[7 * i + 1]);
        if (s.trails[i].length > 300) s.trails[i].splice(0, 2);
      }
    }
  },
  draw() {
    if (!this.paused) this.step(+$('crowdSpeed').value);
    clearCanvas();
    sel().forEach((m, pi) => {
      view = panels[pi] || panels[0];
      clearCanvas(false); drawObstacles(sc.obs);
      const s = this.sims[m]; if (!s) return;
      ctx.fillStyle = colorOf(m); ctx.font = 'bold 13px system-ui'; ctx.textAlign = 'left'; ctx.textBaseline = 'top';
      if (panels.length > 1) ctx.fillText(this.methods[m][0], view.px + 16, view.py + 6);
      const a = s.ag, n = a.length / 7;
      if (s.plans) for (let i = 0; i < n; i++) polyline(s.plans.slice(i * s.T * 2, (i + 1) * s.T * 2), 2, `hsla(${(360 * i / n) | 0},70%,50%,0.18)`, 1.5, [3, 4]);
      for (let i = 0; i < n; i++) {
        const hue = (360 * i / n) | 0, o = 7 * i;
        polyline(s.trails[i] || [], 2, `hsla(${hue},70%,50%,0.35)`, 2);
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
      if (s.failed) {
        ctx.fillStyle = 'rgba(255,255,255,0.8)'; ctx.fillRect(X(world.x0), Y(world.y1), (world.x1 - world.x0) * view.s, (world.y1 - world.y0) * view.s);
        ctx.fillStyle = '#dc2626'; ctx.font = 'bold 15px system-ui'; ctx.textAlign = 'center';
        ctx.fillText(`no plan (${s.attempts} priority orders tried)`, X((world.x0 + world.x1) / 2), Y((world.y0 + world.y1) / 2));
      }
    });
    view = panels[0];
    this.stats();
  },
  stats() {
    const now = performance.now();
    if (now - (this.lastTable || 0) < 160) return;
    this.lastTable = now;
    const ss = sel().map(m => this.sims[m]).filter(Boolean);
    const bt = best(ss.map(s => s.done ? s.t : null)), bg = best(ss.map(s => s.failed ? null : s.minGap), false);
    const out = ss.map(s => ({
      m: s.m, cells: [short(s.m), s.failed ? '<span class="bad">no plan</span>' : s.done ? fmt(s.t, 1, ' s', bt) : `${s.t.toFixed(1)} s…`,
        s.failed || !isFinite(s.minGap) ? '—' : s.minGap < -1e-6 ? `<span class="bad">${s.minGap.toFixed(2)} m</span>` : fmt(s.minGap, 2, ' m', bg),
        s.m === 1 ? (s.failed ? '' : `${s.ms.toFixed(0)} ms${s.attempts > 1 ? ` (#${s.attempts})` : ''}`) : '—'],
    }));
    out.note = 'Time = until everyone has arrived. Min gap &lt; 0 means two robots touched. Plan = centralised planning time (#n: priority order tried). <b>Click</b> to gather all robots.';
    table(['method', 'time', 'min gap', 'plan'], out);
  },
  handles() { return []; },
  onClick(p) {
    // same new goals for every method, starting from where the first sim's robots are
    const s0 = this.sims[sel()[0]]; if (!s0) return;
    const n = s0.ag.length / 7;
    const goalsFor = s => {
      const pos = []; for (let i = 0; i < n; i++) pos.push(s.ag[7 * i], s.ag[7 * i + 1]);
      setInput(pos); W.gather_goals(n, p.x, p.y);
      const g = buf(0), sg = [];
      for (let i = 0; i < n; i++) sg.push(pos[2 * i], pos[2 * i + 1], g[2 * i], g[2 * i + 1]);
      return sg;
    };
    // each method continues from its own robots' positions
    const next = {}, trails = {};
    for (const m of sel()) if (this.sims[m]) { next[m] = goalsFor(this.sims[m]); trails[m] = this.sims[m].trails; }
    this.start(next, false);
    for (const m in trails) this.sims[m].trails = trails[m];
  },
  onEdit() { this.restart(false); },
  onSelect() { fit(); this.restart(false); },
  help: `Each ticked method runs its own crowd on the <b>same scenario</b>, side by side. Try the <b>Doorway</b>.<br><b>Click</b> a map to call every robot to that spot. Robot colours mark the same robot in both panels; × = goal, dashed = planned path.`,
  legend: [['hsl(200,70%,50%)', 'robot (white line = velocity)'], ['hsla(200,70%,50%,0.4)', 'trail']],
};

// ------------------------------------------------------------------ OPS task (unattended fleet)
// The same mission under several operating policies, one panel each. Obstacles
// with `hid` are not on the robots' floor plan; editing them does not restart.
const OPS_COL = ['#ea580c', '#db2777', '#4338ca']; // robots; not the policy colours
const OPS_MODE = ['working', 'to charger', 'charging', 'recovering', 'done', 'stranded', 'in the queue', 'making room', 'letting pass'];
const obsRec = o => o.k === 'rect' ? [0, o.x0, o.y0, o.x1, o.y1] : [1, o.x, o.y, o.r, 0];
const textOf = n => new TextDecoder().decode(new Uint8Array(W.memory.buffer, W.text_ptr(), n));
const esc = s => s.replace(/[&<>]/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;' })[c]);
const opsT = {
  label: 'Unattended fleet',
  methods: [
    ['Everything on', 'Goes to charge when the energy to get home (path distance × 1.3 + 10 % reserve) is about to exceed what is left, backs out of dead ends, recovers when stuck, and replans around what the other robots report.', 'all on'],
    ['No shared reports', 'Robots keep what they find to themselves, so each one has to run into the same blocked aisle or glass wall.', 'no sharing'],
    ['No recovery', 'A robot that stops making progress asks for help at once instead of waiting, backing up and replanning. On the way to the charger that leaves it stranded.', 'no recovery'],
    ['Charge at a fixed 20 %', 'Heads home when the battery shows 20 %, wherever it is. Fine near the charger, but far away 20 % may not be enough to get back.', 'fixed 20 %'],
    ['No charger queue', 'A robot that finds every charger taken does not wait its turn: it stops and asks for help. Robots that are done stay on the charger.', 'no queue'],
    ['No backing up', 'Robots only try to drive around each other. Where there is no room for that they stand nose to nose until an operator comes.', 'no backing up'],
    ['Shared jobs', 'Everything on, and the jobs of all robots form one pool: whoever gets them done soonest takes them, counting battery and charging time. Assigned again whenever something changes; the jobs of a stranded robot go to the others.', 'shared jobs'],
    ['Ignore people', 'Drives at full speed whoever is near; only the bumper stops it. The other policies slow down near people, let them cross, and drive around them or make room when they stay in the way.', 'ignore people'],
  ],
  defaults: [0, 3],
  paused: false, sims: [],
  panels() { return sel().length; },
  enter() {
    const c = $('opsCap');
    if (sc !== this.envSc) {
      this.envSc = sc; c.value = sc.cap; c.dispatchEvent(new Event('input'));
      const n = $('opsN'); n.value = sc.n || 2; n.dispatchEvent(new Event('input'));
      const p = $('opsPeople'); p.value = sc.people || 0; p.dispatchEvent(new Event('input'));
    }
    fit(); this.restart();
  },
  hidden: () => sc.obs.filter(o => o.hid && !(drag && drag.obs === o)),
  fixed: () => sc.obs.filter(o => !o.hid),
  restart() {
    this.planKey = JSON.stringify(this.fixed());
    this.live = new Map(this.hidden().map(o => [o, obsRec(o)]));
    const robots = sc.robots.slice(0, +$('opsN').value);
    const rec = [this.live.size, ...[...this.live].flatMap(([o, r]) => [...r, o.hid === 1 ? 1 : 0]),
      sc.chargers.length, ...sc.chargers.flatMap(c => [c.x, c.y, c.th]),
      robots.length, ...robots.flatMap(r => [r.x, r.y, r.th, r.soc, r.goals.length, ...r.goals.flatMap(g => [g.x, g.y])])];
    W.ops_clear();
    this.sims = sel().map(m => {
      setInput(rec); W.ops_add(m, +$('opsCap').value, 1.5);
      return { m, trails: robots.map(() => []), events: [], done: 0 };
    });
    W.ops_people(+$('opsPeople').value, 1);
    this.logKey = null; this.lastTable = 0;
    this.read();
  },
  read() {
    this.sims.forEach((s, i) => {
      s.done = W.ops_get(i);
      const b = buf(0), paths = buf(1), goals = buf(2), st = buf(3);
      s.known = buf(4); s.waiting = buf(5); s.t = st[0]; s.touched = st[2]; s.closest = st[3]; s.people = st.slice(4); s.robots = [];
      for (let k = 0, o = 0; k * 13 < b.length; k++) {
        const [x, y, th, mode, soc, charger, reached, skipped, n, driven, home, len, rev] = b.subarray(13 * k, 13 * k + 13);
        s.robots.push({ x, y, th, mode, soc, charger, reached, skipped, n, driven, home, rev, path: paths.subarray(o, o + 2 * len), goals: [] });
        o += 2 * len;
      }
      for (let k = 0; k < goals.length; k += 4) s.robots[goals[k]].goals.push({ x: goals[k + 1], y: goals[k + 2], out: goals[k + 3] });
      s.trails.forEach((tr, k) => { W.ops_trail(i, k, tr.length / 2); for (const v of buf(5)) tr.push(v); });
      const len = W.ops_events(i, s.events.length);
      if (len) for (const l of textOf(len).trim().split('\n')) {
        const e = JSON.parse(l); e.text = e.message.replace(/^\[.*?\] robot \d+ \w+: /, ''); s.events.push(e);
      }
    });
  },
  draw() {
    if (!this.paused) { W.ops_step(+$('opsSpeed').value); this.read(); }
    clearCanvas();
    this.sims.forEach((s, i) => { view = panels[i] || panels[0]; this.drawSim(s); });
    view = panels[0];
    this.stats();
  },
  drawSim(s) {
    clearCanvas(false); drawObstacles(this.fixed(), 0.35);
    if (panels.length > 1) {
      ctx.fillStyle = colorOf(s.m); ctx.font = 'bold 13px system-ui'; ctx.textAlign = 'left'; ctx.textBaseline = 'bottom';
      ctx.fillText(this.methods[s.m][0], X(world.x0), Y(world.y1) - 4);
    }
    // unknown obstacles: outline until a robot has found them. The wasm side
    // keeps them in insertion order, as does this.live
    const at = new Map([...this.live.keys()].map((o, i) => [o, i]));
    for (const o of sc.obs) if (o.hid) {
      const c = o.hid === 1 ? '#a16207' : '#0891b2';
      ctx.beginPath();
      if (o.k === 'rect') ctx.rect(X(o.x0), Y(o.y1), (o.x1 - o.x0) * view.s, (o.y1 - o.y0) * view.s);
      else ctx.arc(X(o.x), Y(o.y), o.r * view.s, 0, 2 * PI);
      if (s.known[at.get(o)]) { ctx.fillStyle = c; ctx.fill(); }
      ctx.strokeStyle = c; ctx.lineWidth = 1.5; ctx.setLineDash([4, 3]); ctx.stroke(); ctx.setLineDash([]);
    }
    for (const c of sc.chargers) {
      ctx.save(); ctx.translate(X(c.x + 0.35 * Math.cos(c.th)), Y(c.y + 0.35 * Math.sin(c.th))); ctx.rotate(-c.th);
      ctx.fillStyle = '#16a34a'; ctx.fillRect(-0.1 * view.s, -0.45 * view.s, 0.2 * view.s, 0.9 * view.s); ctx.restore();
    }
    if (sc.chargers.length < s.robots.length) for (let k = 0; k < s.waiting.length; k += 2) {
      ctx.beginPath(); ctx.arc(X(s.waiting[k]), Y(s.waiting[k + 1]), 0.4 * view.s, 0, 2 * PI);
      ctx.strokeStyle = '#16a34a'; ctx.lineWidth = 1.5; ctx.setLineDash([3, 3]); ctx.stroke(); ctx.setLineDash([]);
    }
    s.robots.forEach((r, k) => {
      const c = OPS_COL[k];
      polyline(s.trails[k], 2, c + '40', 2);
      polyline(r.path, 2, c + 'cc', 2, [6, 4]);
      if (r.rev) polyline(r.path.subarray(0, 2 * r.rev), 2, C.rev, 3);
      r.goals.forEach((g, j) => {
        disc(g.x, g.y, Math.max(0.24, 7 / view.s), g.out === 1 ? '#d4d4d4' : '#fff', g.out === 2 ? C.goal : g.out === 1 ? '#a3a3a3' : c, 2);
        ctx.fillStyle = g.out === 2 ? C.goal : g.out === 1 ? '#737373' : c; ctx.font = 'bold 10px system-ui'; ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
        ctx.fillText(g.out === 2 ? '×' : j + 1, X(g.x), Y(g.y) + 0.5);
      });
    });
    for (let k = 0; k < s.people.length; k += 4) {
      const [x, y, fx, fy] = s.people.slice(k, k + 4);
      disc(x, y, Math.max(0.25, 4 / view.s), C.people, '#7c2d12', 1);
      ctx.beginPath(); ctx.moveTo(X(x), Y(y)); ctx.lineTo(X(x + 0.45 * fx), Y(y + 0.45 * fy)); ctx.strokeStyle = '#7c2d12'; ctx.lineWidth = 1.5; ctx.stroke();
    }
    s.robots.forEach((r, k) => {
      const c = OPS_COL[k];
      robotDisc(r.x, r.y, r.th, 0.35, r.mode === 5 ? '#6b7280' : c);
      const w = Math.max(18, Math.min(30, 0.9 * view.s)), x = X(r.x) - w / 2, y = Y(r.y) - 0.35 * view.s - 11;
      ctx.fillStyle = '#fff'; ctx.strokeStyle = '#374151'; ctx.lineWidth = 1;
      ctx.fillRect(x, y, w, 6); ctx.fillStyle = r.soc < 0.2 ? C.goal : r.soc < 0.4 ? C.people : C.start;
      ctx.fillRect(x, y, w * r.soc, 6); ctx.strokeRect(x, y, w, 6);
    });
    // latest notification of each robot, for 6 simulated seconds
    s.robots.forEach((r, k) => {
      const e = s.events.findLast(e => e.robot === k && e.severity !== 'info');
      if (!e || (s.t - e.t_s > 6 && r.mode !== 5)) return;
      ctx.font = '600 11px system-ui';
      const w = ctx.measureText(e.text).width + 12, x = Math.max(view.px + 4, Math.min(view.px + view.w - w - 4, X(r.x) - w / 2)), y = Y(r.y) - 0.35 * view.s - 32;
      ctx.fillStyle = e.severity === 'critical' ? '#dc2626' : '#b45309';
      ctx.beginPath(); ctx.roundRect(x, y, w, 17, 5); ctx.fill();
      ctx.fillStyle = '#fff'; ctx.textAlign = 'left'; ctx.textBaseline = 'middle'; ctx.fillText(e.text, x + 6, y + 9);
    });
  },
  stats() {
    const now = performance.now();
    if (now - (this.lastTable || 0) < 160) return;
    this.lastTable = now;
    const sum = (s, f) => s.robots.reduce((a, r) => a + f(r), 0);
    const ss = this.sims, jobs = ss.map(s => sum(s, r => r.reached)), calls = ss.map(s => s.events.filter(e => e.severity === 'critical').length);
    const bj = best(jobs, false), bc = best(calls), bt = best(ss.map(s => s.done ? s.t : null));
    const walk = ss.some(s => s.people.length);
    const out = ss.map((s, i) => {
      const lost = sum(s, r => r.mode === 5);
      return { m: s.m, cells: [short(s.m), `${jobs[i] === bj ? `<b>${jobs[i]}</b>` : jobs[i]}/${sum(s, r => r.n)}`,
        lost ? `<span class="bad">${lost}</span>` : '0', calls[i] === bc ? `<b>${calls[i]}</b>` : calls[i],
        ...(walk ? [s.touched ? `<span class="bad">${s.touched}</span>` : '0'] : []),
        s.done ? fmt(s.t, 0, ' s', bt) : `${s.t.toFixed(0)} s…`] };
    });
    const f = ss.find(s => s.m === focus()) || ss[0];
    out.extra = '<table class="res" style="margin-top:8px"><tr><th></th><th>robot</th><th>state</th><th>battery</th><th>to charger</th></tr>' + f.robots.map((r, k) =>
      `<tr><td><span class="dot" style="background:${OPS_COL[k]}"></span></td><td>${k}</td><td>${r.mode === 5 ? '<span class="bad">stranded</span>' : OPS_MODE[r.mode]}</td><td>${(r.soc * 100).toFixed(0)} %</td><td>${r.mode === 2 || (r.mode === 4 && r.charger >= 0) ? 'docked' : isFinite(r.home) ? r.home.toFixed(1) + ' m' : '<span class="bad">no way</span>'}</td></tr>`).join('') + '</table>';
    out.note = 'Lost = stranded robots. Calls = times an operator was called.' + (walk ? ` Touched = times a robot drove into a person; closest while driving: ${ss.map(s => `${short(s.m)} ${isFinite(s.closest) ? s.closest.toFixed(2) + ' m' : '—'}`).join(', ')}.` : '') + ' Below: robots of the focused policy.';
    table(['policy', 'jobs', 'lost', 'calls', ...(walk ? ['touched'] : []), 'time'], out);
    const key = `${f.m}:${f.events.length}`;
    if (key !== this.logKey) {
      this.logKey = key;
      $('opsLog').innerHTML = f.events.slice(-60).reverse().map(e =>
        `<div class="${e.severity}"><i>${e.t_s.toFixed(0)} s</i><span class="dot" style="background:${OPS_COL[e.robot]}"></span><span>${esc(e.text)}</span></div>`).join('');
    }
  },
  handles() { return sc.robots.slice(0, +$('opsN').value).flatMap(r => r.goals); },
  onDrag() { this.moved = true; },
  onDrop() { if (this.moved) this.restart(); this.moved = false; },
  onClick(p) {
    // the robot of the focused fleet nearest to the click gets the job, in every panel
    const f = this.sims.find(s => s.m === focus()) || this.sims[0];
    const near = f.robots.map((r, k) => [r.mode === 5 ? Infinity : hypot(r.x - p.x, r.y - p.y), k]).sort((a, b) => a[0] - b[0])[0];
    if (!isFinite(near[0])) { toast('all robots are stranded: restart'); return; }
    W.ops_add_goal(near[1], p.x, p.y);
    toast(f.m === 6 ? 'job added to the pool' : `job sent to robot ${near[1]}`);
  },
  newObs(o) { const v = +$('opsKind').value; if (v) o.hid = v; },
  onEdit() {
    if (JSON.stringify(this.fixed()) !== this.planKey) { this.restart(); return; }
    const now = new Set(sc.obs.filter(o => o.hid));
    for (const [o, r] of [...this.live]) if (!now.has(o)) { W.ops_remove_hidden(...r); this.live.delete(o); }
    for (const o of now) if (!this.live.has(o)) {
      const near = r => o.k === 'rect' ? hypot(Math.max(o.x0 - r.x, 0, r.x - o.x1), Math.max(o.y0 - r.y, 0, r.y - o.y1)) : hypot(o.x - r.x, o.y - r.y) - o.r;
      if (this.sims.some(s => s.robots.some(r => near(r) < 0.36))) { sc.obs.splice(sc.obs.indexOf(o), 1); toast('a robot is standing there'); continue; }
      this.live.set(o, obsRec(o)); W.ops_add_hidden(...obsRec(o), o.hid === 1 ? 1 : 0);
    }
    this.read();
  },
  onSelect() { fit(); this.restart(); },
  help: `Two or three robots work through their numbered jobs without an operator, once per ticked policy.<br><b>Draw</b> a box or disc in front of a moving robot, or <b>erase</b> one: the mission goes on and the robots have to find out. <b>Click</b> the map to send the nearest robot another job; <b>drag</b> a job to move it (restarts).<br>Try <b>Long haul</b> with the fixed 20 % policy, and <b>One shared charger</b> without the queue, <b>One-lane corridor</b> without backing up, <b>All jobs on one robot</b> with shared jobs, <b>People walking around</b> with a fleet that ignores them.`,
  legend: [['#a16207', 'not on the floor plan, lidar sees it (outline: nobody has found it yet)'], ['#0891b2', 'glass: found only by bumping into it'], [C.rev, 'reversing (dead end, undocking)'], ['#16a34a', 'charger; dashed circle: place to wait for it'], [C.people, 'people; the line shows where they are heading']],
};

// ------------------------------------------------------------------ CLEAN task (coverage, patrol)
const cleanT = {
  label: 'Cleaning & patrol',
  methods: [
    ['Boustrophedon coverage', 'Back-and-forth sweeps spaced one tool width apart over all reachable free space, linked by A* transfers (cleaning, mowing, inspection).', 'Coverage'],
    ['Patrol: nearest neighbour + 2-opt', 'Orders the waypoints by nearest neighbour, then improves the tour with 2-opt swaps over A* path costs.', 'NN + 2-opt'],
    ['Patrol: visit in click order', 'Baseline: visits the waypoints in the order they were placed, A* between each pair.', 'Click order'],
  ],
  defaults: [1, 2],
  groups: [[0], [1, 2]], // coverage and patrol are different jobs: tick one group at a time
  res: {}, pend: {}, t0: 0,
  enter() { this.syncUi(); this.plan(); },
  cov() { return sel().includes(0); },
  syncUi() {
    document.querySelectorAll('.cov-only').forEach(e => e.classList.toggle('hidden', !this.cov()));
    document.querySelectorAll('.tour-only').forEach(e => e.classList.toggle('hidden', this.cov()));
  },
  plan() {
    const p = { start: { ...sc.start }, radius: +$('cRadius').value, tool: +$('tool').value, wps: sc.wps.map(q => ({ ...q })), closed: $('closed').checked };
    launch(this, 'clean', sel(), () => p, (m, r) => {
      if (!r.ok) r.path = r.aux = r.st = new Float64Array(0);
      this.res[m] = r; this.t0 = performance.now();
    }, !this.dragging);
  },
  stats() {
    const rows = sel().map(m => this.res[m]).filter(Boolean);
    if (this.cov()) {
      const r = rows[0];
      if (!r) { stats('⏳ planning the coverage…'); return; }
      table(['method', 'sweeps', 'length', 'covered'], [{ m: 0, cells: r.ok ? [short(0), r.st[1], `${r.st[0].toFixed(1)} m`, `${(r.st[2] * 100).toFixed(1)}%`] : [short(0), '—', '—', 'no plan'] }]);
      return;
    }
    const bl = best(rows.map(r => r.ok ? r.st[0] : null));
    const out = ordered(this, r => ({ m: r.m, cells: [short(r.m), r.ok ? fmt(r.st[0], 1, ' m', bl) : '<span class="bad">—</span>', r.ok ? Array.from(r.aux, i => i + 1).join('→') : '', `${r.ms.toFixed(0)} ms`] }), 4);
    out.extra = timing(this);
    out.note = sc.wps.length ? 'Click the map to add waypoints; drag or erase them.' : '<span class="bad">click the map to add waypoints</span>';
    table(['method', 'length', 'order', 'time'], out);
  },
  draw(now) {
    clearCanvas(); drawObstacles(sc.obs, +$('cRadius').value);
    const spd = +$('cSpeed').value * 0.4;
    const order = sel().filter(m => this.res[m]?.ok).sort((a, b) => (a === focus()) - (b === focus()));
    const lens = order.map(m => pathLen(this.res[m].path));
    const d = Object.keys(this.pend).length ? 0 : raceT(now, this.t0, lens, spd / RACE_V);
    for (const m of order) {
      const r = this.res[m], L = pathLen(r.path), pos = along(r.path, Math.min(1, d / L));
      if (m === 0) {
        const tool = +$('tool').value * view.s, n = r.path.length / 2;
        ctx.lineCap = 'round'; ctx.lineJoin = 'round';
        for (let i = 1; i < n; i++) {
          if (!r.aux[i]) continue; // sweeping[i]: the segment ending at point i is a sweep
          ctx.strokeStyle = i <= pos.i ? 'rgba(34,197,94,0.28)' : 'rgba(37,99,235,0.06)'; ctx.lineWidth = tool;
          ctx.beginPath(); ctx.moveTo(X(r.path[2 * i - 2]), Y(r.path[2 * i - 1]));
          if (i === pos.i + 1) ctx.lineTo(X(pos.x), Y(pos.y)); else ctx.lineTo(X(r.path[2 * i]), Y(r.path[2 * i + 1]));
          ctx.stroke();
        }
        for (let i = 1; i < n; i++) {
          ctx.strokeStyle = r.aux[i] ? 'rgba(37,99,235,0.55)' : 'rgba(220,38,38,0.6)';
          ctx.lineWidth = 1.2; ctx.setLineDash(r.aux[i] ? [] : [4, 3]);
          ctx.beginPath(); ctx.moveTo(X(r.path[2 * i - 2]), Y(r.path[2 * i - 1])); ctx.lineTo(X(r.path[2 * i]), Y(r.path[2 * i + 1])); ctx.stroke();
        }
        ctx.setLineDash([]);
      } else {
        polyline(r.path, 2, colorOf(m) + '55', m === focus() ? 4 : 3);
        polyline(r.path, 2, colorOf(m), m === focus() ? 4 : 3, [], pos.i + 1);
      }
    }
    for (const m of order) {
      const r = this.res[m], pos = along(r.path, Math.min(1, d / pathLen(r.path)));
      robotDisc(pos.x, pos.y, pos.th, +$('cRadius').value, m === 0 ? C.path : colorOf(m));
    }
    if (!this.cov()) sc.wps.forEach((p, i) => marker(p, '#475569', String(i + 1)));
    marker(sc.start, C.start, 'S');
  },
  handles() { return this.cov() ? [sc.start] : [sc.start, ...sc.wps]; },
  onClick(p) { if (!this.cov()) { sc.wps.push({ x: p.x, y: p.y }); this.plan(); } },
  onErase(p) {
    if (this.cov()) return false;
    const i = sc.wps.findIndex(q => hypot(q.x - p.x, q.y - p.y) < 14 / view.s);
    if (i < 0) return false;
    sc.wps.splice(i, 1); this.plan(); return true;
  },
  onDrop() { this.plan(); },
  onEdit() { this.plan(); },
  onSelect() { this.syncUi(); this.plan(); },
  help: `<b>Patrol</b>: tick both tour methods to drive them on the <b>same waypoints</b> at equal speed. Click to add waypoints, drag them, Erase removes one.<br><b>Coverage</b> (a different job, ticked on its own): green is the area cleaned so far, red dashes are transfers between sweeps.`,
  legend: [['rgba(34,197,94,0.6)', 'cleaned swath'], ['rgba(220,38,38,0.7)', 'transfer between sweeps'], ['#475569', 'patrol waypoints']],
};

// ------------------------------------------------------------------ ARM task
const LINKS = { 2: [1.4, 1.0], 3: [1.0, 0.8, 0.6], 4: [0.8, 0.6, 0.5, 0.45] };
const armT = {
  label: 'Robot arm',
  methods: [
    ['RRT', 'Random tree in joint space. Grey lines join end-effector positions of the focused method\'s tree nodes.'],
    ['RRT*', 'RRT with rewiring: shorter joint-space motions as iterations grow (budget capped at 3000).'],
    ['RRT-Connect', 'Two joint-space trees that try to connect: the usual choice for arms.'],
    ['PRM', 'Roadmap of random collision-free arm configurations, then a graph search.'],
  ],
  defaults: [0, 2],
  res: {}, pend: {}, gen: 0, t0: 0, ikA: null, ikB: null,
  enter() { this.setup(); this.plan(); },
  setup() {
    this.L = LINKS[$('links').value];
    setInput([0, 0, 2.9, ...this.L]); W.arm_set();
  },
  fk(q) {
    const pts = [0, 0]; let a = 0, x = 0, y = 0;
    for (let i = 0; i < q.length; i++) { a += q[i]; x += this.L[i] * Math.cos(a); y += this.L[i] * Math.sin(a); pts.push(x, y); }
    return pts;
  },
  plan() {
    const p = { links: this.L.slice(), pick: { ...sc.pick }, place: { ...sc.place }, iters: +$('armIters').value, seed: +$('armSeed').value };
    this.ikA = this.ikB = null;
    const g = ++this.gen;
    launch(this, 'arm', sel(), () => p, (a, r) => {
      if (g !== this.gen) return; // P or D is being dragged
      const dof = p.links.length;
      if (dof !== this.L.length) return; // links changed meanwhile
      if (r.ends) { r.qa = r.ends.slice(0, dof); r.qb = r.ends.slice(dof); }
      r.st ??= 0;
      // joint-space length of the smoothed path drives the animation speed
      const n = r.path ? r.path.length / dof : 0; r.len = 0;
      for (let i = 1; i < n; i++) { let d = 0; for (let j = 0; j < dof; j++) d += (r.path[i * dof + j] - r.path[(i - 1) * dof + j]) ** 2; r.len += Math.sqrt(d); }
      this.res[a] = r; this.t0 = performance.now();
    });
  },
  stats() {
    const rows = sel().map(a => this.res[a]).filter(Boolean);
    const any = rows.find(r => !r.failed);
    if (any && (any.st === 2 || any.st === 3)) { stats(`${any.st === 2 ? 'pick' : 'place'} point unreachable without collision ✗\n(move P / D or change the links)`); return; }
    const bs = best(rows.map(r => r.st === 1 ? r.stats[2] : null)), bt = best(rows.map(r => r.ms));
    const out = ordered(this, r => ({ m: r.m, cells: [short(r.m), r.st === 1 ? fmt(r.stats[2], 2, ' rad', bs) : '<span class="bad">no path</span>', r.stats ? `${r.stats[4] | 0}` : '—', fmt(r.ms, 0, ' ms', bt)] }), 4);
    out.extra = timing(this);
    out.note = 'Joint path = total joint motion after shortcutting. All arms move at the same joint speed.';
    table(['method', 'joint path', 'nodes', 'time'], out);
  },
  qAt(r, d) {
    const P = r.path, dof = this.L.length, n = P.length / dof;
    if (n < 2) return Array.from(P.slice(0, dof));
    // walk d radians of joint motion along the path
    for (let i = 1; i < n; i++) {
      let seg = 0; for (let j = 0; j < dof; j++) seg += (P[i * dof + j] - P[(i - 1) * dof + j]) ** 2; seg = Math.sqrt(seg);
      if (d <= seg || i === n - 1) { const u = seg > 0 ? Math.min(1, d / seg) : 1; return Array.from({ length: dof }, (_, j) => lerp(P[(i - 1) * dof + j], P[i * dof + j], u)); }
      d -= seg;
    }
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
    const reach = this.L.reduce((a, b) => a + b, 0);
    ctx.strokeStyle = 'rgba(37,99,235,0.15)'; ctx.setLineDash([5, 5]); ctx.lineWidth = 1.5;
    ctx.beginPath(); ctx.arc(X(0), Y(0), reach * view.s, 0, 2 * PI); ctx.stroke(); ctx.setLineDash([]);
    ctx.fillStyle = '#1d2433'; ctx.fillRect(X(-0.2), Y(0), 0.4 * view.s, 0.3 * view.s);
    const f = this.res[focus()];
    if (f && f.edges.length) edges(f.edges, 'rgba(100,116,139,0.22)');
    if (this.ikA) this.drawArm(this.ikA, C.start, 0.35);
    if (this.ikB) this.drawArm(this.ikB, C.goal, 0.35);
    const order = sel().filter(a => this.res[a]?.st === 1).sort((a, b) => (a === focus()) - (b === focus()));
    if (order.length) {
      const r0 = this.res[order[0]];
      this.drawArm(r0.qa, C.start, 0.2); this.drawArm(r0.qb, C.goal, 0.2);
    }
    for (const a of order) {
      const r = this.res[a], tr = [];
      for (let k = 0; k <= 80; k++) { const p = this.fk(this.qAt(r, r.len * k / 80)); tr.push(p[p.length - 2], p[p.length - 1]); }
      polyline(tr, 2, colorOf(a), a === focus() ? 3 : 2, [5, 4]);
    }
    const d = Object.keys(this.pend).length ? 0 : raceT(now, this.t0, order.map(a => this.res[a].len), 0.4);
    for (const a of order) {
      const r = this.res[a];
      const pts = this.drawArm(this.qAt(r, Math.min(d, r.len)), colorOf(a), a === focus() ? 1 : 0.6, a === focus() ? 9 : 6);
      const ee = { x: pts[pts.length - 2], y: pts[pts.length - 1] };
      ctx.fillStyle = '#f59e0b'; ctx.fillRect(X(ee.x - 0.08), Y(ee.y + 0.06), 0.16 * view.s, 0.12 * view.s);
    }
    marker(sc.pick, C.start, 'P'); marker(sc.place, C.goal, 'D');
  },
  handles() { return [sc.pick, sc.place]; },
  onDrag(h) {
    this.gen++; this.res = {}; this.pend = {}; this.batch = null; pool.cancel('arm:');
    const ok = W.arm_ik(h.x, h.y, 1);
    const q = ok ? Array.from(buf(0)) : null;
    if (h === sc.pick) this.ikA = q; else this.ikB = q;
    stats(ok ? 'release to plan…' : 'no collision-free IK here ✗');
  },
  onDrop() { this.plan(); },
  onEdit() { this.plan(); },
  onSelect() { this.plan(); },
  help: `Tick several planners to move the <b>same arm</b> from P (pick) to D (place); their arms then move side by side at equal joint speed, dashed lines trace the gripper.<br><b>Drag P / D</b>, draw obstacles, or change the number of links.`,
  legend: [[C.start, 'pick configuration'], [C.goal, 'place configuration'], ['#f59e0b', 'part in the gripper']],
};


// ------------------------------------------------------------------ 3D view
// A small perspective renderer on the 2D canvas: orbit camera, painter's
// algorithm over boxes, spheres and capsules, shaded by one directional light.
const v3 = {
  sub: (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]],
  add: (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]],
  k: (a, s) => [a[0] * s, a[1] * s, a[2] * s],
  dot: (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2],
  cross: (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]],
  unit: a => { const n = Math.hypot(...a) || 1; return [a[0] / n, a[1] / n, a[2] / n]; },
};
const cam = { yaw: -0.75, pitch: 0.42, dist: 3.1, at: [0.15, 0.05, 0.4] };
const LIGHT = v3.unit([0.35, -0.5, 0.8]);
let C3 = null;
function setCam(w, h) {
  const cp = Math.cos(cam.pitch);
  const eye = v3.add(cam.at, [cam.dist * cp * Math.cos(cam.yaw), cam.dist * cp * Math.sin(cam.yaw), cam.dist * Math.sin(cam.pitch)]);
  const f = v3.unit(v3.sub(cam.at, eye)), r = v3.unit(v3.cross(f, [0, 0, 1])), u = v3.cross(r, f);
  C3 = { eye, f, r, u, F: Math.min(h, w * 1.2) / (2 * Math.tan(0.42)), cx: w / 2, cy: h / 2 };
}
function P3(p) {
  const d = v3.sub(p, C3.eye), z = v3.dot(d, C3.f);
  return { x: C3.cx + C3.F * v3.dot(d, C3.r) / z, y: C3.cy - C3.F * v3.dot(d, C3.u) / z, z };
}
// point where the pixel's ray meets the horizontal plane at height zh
function rayToPlane(px, py, zh) {
  const d = v3.add(C3.f, v3.add(v3.k(C3.r, (px - C3.cx) / C3.F), v3.k(C3.u, -(py - C3.cy) / C3.F)));
  if (Math.abs(d[2]) < 1e-6) return null;
  const t = (zh - C3.eye[2]) / d[2];
  return t > 0 ? v3.add(C3.eye, v3.k(d, t)) : null;
}
const rgb = hex => [1, 3, 5].map(i => parseInt(hex.slice(i, i + 2), 16));
const shadeCol = (c, k, a = 1) => `rgba(${c.map(v => Math.min(255, v * k) | 0).join(',')},${a})`;
let prims = [];
const addPrim = (z, f) => { if (z > 0.05) prims.push({ z, f }); };
function flushPrims() { prims.sort((a, b) => b.z - a.z); for (const p of prims) p.f(); prims = []; ctx.globalAlpha = 1; }
function line3(a, b) { ctx.beginPath(); ctx.moveTo(a.x, a.y); ctx.lineTo(b.x, b.y); ctx.stroke(); }
function box3(o, col = '#8a93a8') {
  const [x0, y0, z0] = o.min, [x1, y1, z1] = o.max, c = rgb(col);
  const faces = [
    [[0, 0, -1], [[x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0]]], [[0, 0, 1], [[x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]]],
    [[-1, 0, 0], [[x0, y0, z0], [x0, y1, z0], [x0, y1, z1], [x0, y0, z1]]], [[1, 0, 0], [[x1, y0, z0], [x1, y1, z0], [x1, y1, z1], [x1, y0, z1]]],
    [[0, -1, 0], [[x0, y0, z0], [x1, y0, z0], [x1, y0, z1], [x0, y0, z1]]], [[0, 1, 0], [[x0, y1, z0], [x1, y1, z0], [x1, y1, z1], [x0, y1, z1]]],
  ];
  for (const [n, q] of faces) {
    const ctr = v3.k(q.reduce((a, b) => v3.add(a, b)), 0.25);
    if (v3.dot(n, v3.sub(ctr, C3.eye)) >= 0) continue; // back face
    const pts = q.map(P3), k = 0.62 + 0.38 * Math.max(0, v3.dot(n, LIGHT));
    addPrim(P3(ctr).z + 0.02, () => {
      ctx.beginPath(); pts.forEach((p, i) => (i ? ctx.lineTo(p.x, p.y) : ctx.moveTo(p.x, p.y))); ctx.closePath();
      ctx.fillStyle = shadeCol(c, k); ctx.fill(); ctx.strokeStyle = shadeCol(c, 0.7); ctx.lineWidth = 1; ctx.stroke();
    });
  }
}
function sphere3(c3, r, col, alpha = 1) {
  const p = P3(c3), R = r * C3.F / p.z, c = rgb(col);
  addPrim(p.z, () => {
    const g = ctx.createRadialGradient(p.x - R * 0.35, p.y - R * 0.4, R * 0.1, p.x, p.y, R);
    g.addColorStop(0, shadeCol(c, 1.35, alpha)); g.addColorStop(1, shadeCol(c, 0.65, alpha));
    ctx.beginPath(); ctx.arc(p.x, p.y, R, 0, 2 * PI); ctx.fillStyle = g; ctx.fill();
  });
}
function capsule3(a3, b3, r, col, alpha = 1) {
  const a = P3(a3), b = P3(b3), z = (a.z + b.z) / 2, c = rgb(col);
  if (a.z < 0.05 || b.z < 0.05) return;
  const w = 2 * r * C3.F / z;
  addPrim(z, () => {
    ctx.globalAlpha = alpha; ctx.lineCap = 'round';
    ctx.strokeStyle = shadeCol(c, 0.8); ctx.lineWidth = w; line3(a, b);
    // highlight stripe on the lit (upper) side
    let nx = -(b.y - a.y), ny = b.x - a.x; const nl = Math.hypot(nx, ny) || 1; nx /= nl; ny /= nl;
    if (ny > 0) { nx = -nx; ny = -ny; }
    const o = w * 0.2;
    ctx.strokeStyle = shadeCol(c, 1.3); ctx.lineWidth = w * 0.3;
    line3({ x: a.x + nx * o, y: a.y + ny * o }, { x: b.x + nx * o, y: b.y + ny * o });
    ctx.globalAlpha = 1;
  });
}
const ARM_R = [0.09, 0.06, 0.06, 0.05, 0.045, 0.04, 0.03];
// arm points: 8 xyz triples (base, 6 joint frames, tool point)
function arm3(pts, off, col, alpha, payload) {
  const p = i => [pts[off + 3 * i], pts[off + 3 * i + 1], pts[off + 3 * i + 2]];
  for (let i = 0; i < 7; i++) capsule3(p(i), p(i + 1), ARM_R[i], i === 0 ? '#5b6475' : col, alpha);
  for (const i of [1, 2, 3, 5]) sphere3(p(i), ARM_R[Math.min(i, 5)] * 1.05, '#3b4252', alpha);
  sphere3(p(7), payload > 0 ? 0.03 + 0.012 * payload : 0.035, payload > 0 ? '#f59e0b' : '#94a3b8', alpha);
}
function armShadow(pts, off) {
  ctx.strokeStyle = 'rgba(30,35,50,0.06)'; ctx.lineCap = 'round';
  for (let i = 1; i < 7; i++) {
    const a = P3([pts[off + 3 * i], pts[off + 3 * i + 1], 0]), b = P3([pts[off + 3 * i + 3], pts[off + 3 * i + 4], 0]);
    ctx.lineWidth = 2 * ARM_R[i] * C3.F / ((a.z + b.z) / 2); line3(a, b);
  }
}
function floor3() {
  const S = 1.2, c = [[-S, -S, 0], [S, -S, 0], [S, S, 0], [-S, S, 0]].map(P3);
  ctx.beginPath(); c.forEach((p, i) => (i ? ctx.lineTo(p.x, p.y) : ctx.moveTo(p.x, p.y))); ctx.closePath();
  ctx.fillStyle = '#fbfaf7'; ctx.fill();
  for (let v = -S; v <= S + 1e-9; v += 0.1) {
    const major = Math.abs(v * 2 - Math.round(v * 2)) < 1e-6;
    ctx.strokeStyle = major ? '#e2dfd6' : '#efede6'; ctx.lineWidth = 1;
    line3(P3([v, -S, 0]), P3([v, S, 0])); line3(P3([-S, v, 0]), P3([S, v, 0]));
  }
  // x / y axes from the base
  ctx.lineWidth = 2;
  ctx.strokeStyle = 'rgba(220,38,38,0.5)'; line3(P3([0, 0, 0]), P3([0.3, 0, 0]));
  ctx.strokeStyle = 'rgba(22,163,74,0.5)'; line3(P3([0, 0, 0]), P3([0, 0.3, 0]));
}
// little time plot in pixel coordinates
function plot(x, y, w, h, title, series, tMax, yMin, yMax, tNow, hlines = []) {
  ctx.fillStyle = '#fff'; ctx.fillRect(x, y, w, h);
  ctx.strokeStyle = '#e5e7eb'; ctx.lineWidth = 1; ctx.strokeRect(x + 0.5, y + 0.5, w - 1, h - 1);
  const px = t => x + 34 + (w - 42) * t / tMax, py = v => y + h - 16 - (h - 44) * (v - yMin) / (yMax - yMin || 1);
  ctx.fillStyle = '#6b7280'; ctx.font = '11px system-ui'; ctx.textAlign = 'left'; ctx.textBaseline = 'top';
  ctx.fillText(title, x + 8, y + 5);
  ctx.textAlign = 'right'; ctx.textBaseline = 'middle';
  for (const v of [yMin, (yMin + yMax) / 2, yMax]) { ctx.fillText(Math.abs(v) >= 10 ? v.toFixed(0) : v.toFixed(1), x + 30, py(v)); ctx.strokeStyle = '#f1f1f1'; line3({ x: px(0), y: py(v) }, { x: px(tMax), y: py(v) }); }
  ctx.textAlign = 'center'; ctx.textBaseline = 'top';
  for (let t = 0; t <= tMax; t += tMax > 6 ? 2 : 1) ctx.fillText(`${t}s`, px(t), y + h - 13);
  ctx.setLineDash([4, 3]); ctx.strokeStyle = 'rgba(220,38,38,0.6)';
  for (const v of hlines) line3({ x: px(0), y: py(v) }, { x: px(tMax), y: py(v) });
  ctx.setLineDash([]);
  for (const s of series) {
    ctx.strokeStyle = s.color; ctx.lineWidth = s.width || 1.5; ctx.beginPath();
    const n = s.data.length / s.stride;
    for (let i = 0; i < n; i++) { const X_ = px(i * 0.01), Y_ = py(Math.max(yMin, Math.min(yMax, s.data[i * s.stride + s.off]))); i ? ctx.lineTo(X_, Y_) : ctx.moveTo(X_, Y_); }
    ctx.stroke();
  }
  ctx.strokeStyle = '#1d2433'; ctx.lineWidth = 1; line3({ x: px(tNow), y: y + 24 }, { x: px(tNow), y: y + h - 16 });
}

// ------------------------------------------------------------------ 3D ARM DYNAMICS task
const dynT = {
  label: '3D arm dynamics',
  noEdit: true,
  methods: [
    ['PD (independent joints)', 'Each joint is a spring-damper towards the reference: τ = Kp e + Kd ė. Nothing holds the arm up against gravity, so it sags and lags.', 'PD'],
    ['PD + gravity compensation', 'Adds the gravity torques g(q), computed by RNE with q̇ = q̈ = 0: no sag at rest, but inertial and Coriolis forces still make it lag on fast moves.', 'PD + g(q)'],
    ['RNE feed-forward + PD', 'τ = RNE(q_d, q̇_d, q̈_d) + Kp e + Kd ė: recursive Newton-Euler gives the torques the reference motion needs; PD corrects the rest.', 'FF + PD'],
    ['Computed torque (RNE)', 'τ = M(q)(q̈_d + Kp e + Kd ė) + C(q,q̇)q̇ + g(q), in one RNE call at the measured state: every joint becomes a decoupled linear system.', 'Computed torque'],
  ],
  defaults: [0, 1, 3],
  res: {}, pend: {}, ref: null, gen: 0, t0: 0, ghost: null, drag: null,
  enter() { this.setObs(); this.replan(); },
  setObs() {
    setInput(sc.obs3.flatMap(o => o.k === 'box' ? [0, ...o.min, ...o.max] : [1, ...o.c, o.r, 0, 0]));
    W.arm3_obstacles(sc.obs3.length);
  },
  replan() {
    const g = ++this.gen;
    this.ref = null; this.res = {}; this.pend = {}; this.batch = null; this.ghost = null;
    pool.cancel('dyn:');
    this.planning = performance.now();
    const job = { kind: 'dynplan', obs3: sc.obs3, pick: { ...sc.pick }, place: { ...sc.place }, iters: +$('dIters').value, seed: +$('dSeed').value };
    pool.request('dynplan', job, (r, ms) => {
      if (g !== this.gen || TASKS[task] !== this) return;
      this.planning = null;
      this.ref = r ? { ...r, ms } : { st: 0, ms };
      if (this.ref.st === 1) {
        // pose at the pick point, shown until the simulations arrive
        setInput(Array.from(r.ends.slice(0, 6))); W.arm3_fk(); this.ref.startPts = buf(0);
        this.sim();
      } else this.stats();
    });
    this.stats();
  },
  sim() {
    if (!this.ref) return;
    if (this.ref.st !== 1) { this.stats(); return; }
    const load = +$('dLoad').value;
    const p = { obs3: sc.obs3, wps: Array.from(this.ref.wps), n: this.ref.wps.length / 6, speed: +$('dSpeed').value, payload: load, model: $('dKnown').checked ? load : 0, wn: +$('dWn').value };
    launch(this, 'dyn', sel(), () => p, (m, r) => { this.res[m] = r; this.t0 = performance.now(); });
  },
  stats() {
    if (this.drag?.h) { stats(this.ghost ? 'release to plan…' : 'no collision-free IK here ✗'); return; }
    if (this.planning) { stats('⏳ planning the motion: RRT-Connect in the 6-D joint space…'); return; }
    const ref = this.ref;
    if (!ref) return;
    if (ref.st !== 1) {
      stats(ref.st === 2 ? 'pick pose unreachable ✗ (move P)' : ref.st === 3 ? 'place pose unreachable ✗ (move D)' : 'no collision-free path found ✗\ntry more iterations or another seed');
      return;
    }
    const rows = sel().map(m => this.res[m]).filter(r => r && !r.failed);
    const be = best(rows.map(r => r.st[2] * 1000)), bf = best(rows.map(r => r.st[4] * 1000)), bw = best(rows.map(r => r.st[6]));
    const out = ordered(this, r => ({
      m: r.m, cells: r.failed ? [short(r.m), '<span class="bad">error</span>', '', '', '', ''] : [short(r.m), fmt(r.st[2] * 1000, 1, ' mm', be), fmt(r.st[4] * 1000, 1, ' mm', bf),
        `${(r.st[5] * 100).toFixed(0)}%${r.st[7] > 0.001 ? ' <span class="bad">sat</span>' : ''}`, fmt(r.st[6], 0, ' J', bw), r.st[8] < 0 ? '<span class="bad">hit ✗</span>' : '✓'],
    }), 6);
    const load = +$('dLoad').value;
    out.note = `Reference: ${ref.wps.length / 6} via points from RRT-Connect (${ref.ms.toFixed(0)} ms), quintic segments. ` +
      `Error = tool position vs reference; peak τ = largest |τ| / limit; work = ∫Σ|τ q̇| dt. Payload ${load} kg${$('dKnown').checked || !load ? '' : ', <b>unknown</b> to the controllers'}.`;
    out.extra = timing(this);
    table(['method', 'max err', 'final', 'peak τ', 'work', 'clear'], out);
  },
  frameAt(now, r) {
    const nf = r.st[1], dur = nf * 0.01;
    const t = ((now - this.t0) / 1000 * +$('dPlay').value) % (dur + 1.0);
    return Math.min(nf - 1, Math.floor(t / 0.01));
  },
  draw(now) {
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    const Wc = cv.width / dpr, H = cv.height / dpr, plotH = Math.max(120, Math.min(200, H * 0.28)), h3 = H - plotH;
    ctx.fillStyle = '#f4f3ef'; ctx.fillRect(0, 0, Wc, H);
    setCam(Wc, h3);
    ctx.save(); ctx.beginPath(); ctx.rect(0, 0, Wc, h3); ctx.clip();
    floor3();
    const order = sel().filter(m => this.res[m]?.ok && !this.res[m].failed).sort((a, b) => (a === focus()) - (b === focus()));
    const load = +$('dLoad').value;
    const any = order.length ? this.res[order[0]] : null;
    const fi = any ? this.frameAt(now, any) : 0;
    for (const m of order) armShadow(this.res[m].act, fi * 24);
    // search tree of the planner, in tool positions
    if (this.ref?.edges?.length && !any) {
      const e = this.ref.edges; ctx.strokeStyle = 'rgba(100,116,139,0.25)'; ctx.lineWidth = 1;
      for (let i = 0; i < e.length; i += 6) line3(P3([e[i], e[i + 1], e[i + 2]]), P3([e[i + 3], e[i + 4], e[i + 5]]));
    }
    for (const o of sc.obs3) o.k === 'box' ? box3(o) : sphere3(o.c, o.r, '#8a93a8');
    if (any) {
      // reference tool path (dashed) and each controller's tool trace so far
      const rp = any.ref, nf = any.st[1];
      for (let i = 1; i < nf; i += 2) {
        const a = P3([rp[(i - 1) * 24 + 21], rp[(i - 1) * 24 + 22], rp[(i - 1) * 24 + 23]]), b = P3([rp[i * 24 + 21], rp[i * 24 + 22], rp[i * 24 + 23]]);
        addPrim((a.z + b.z) / 2, () => { ctx.strokeStyle = 'rgba(29,36,51,0.45)'; ctx.lineWidth = 1.5; line3(a, b); });
      }
      for (const m of order) {
        const ap = this.res[m].act, col = colorOf(m);
        for (let i = 1; i <= fi; i++) {
          const a = P3([ap[(i - 1) * 24 + 21], ap[(i - 1) * 24 + 22], ap[(i - 1) * 24 + 23]]), b = P3([ap[i * 24 + 21], ap[i * 24 + 22], ap[i * 24 + 23]]);
          addPrim((a.z + b.z) / 2 - 0.01, () => { ctx.strokeStyle = col; ctx.lineWidth = m === focus() ? 2.5 : 1.5; line3(a, b); });
        }
        arm3(ap, fi * 24, col, m === focus() ? 1 : 0.5, load);
      }
      // ghost of the reference pose
      arm3(rp, fi * 24, '#cbd5e1', 0.22, 0);
    } else if (this.ghost) arm3(this.ghost, 0, this.ghostOk ? '#94a3b8' : '#dc2626', 0.6, load);
    else if (this.ref?.startPts) arm3(this.ref.startPts, 0, colorOf(focus()), 0.8, load);
    flushPrims();
    for (const [p, c, l] of [[sc.pick, C.start, 'P'], [sc.place, C.goal, 'D']]) {
      const q = P3([p.x, p.y, p.z]), f = P3([p.x, p.y, 0]), d = P3(v3.sub([p.x, p.y, p.z], v3.k(p.dir, 0.16)));
      ctx.setLineDash([3, 3]); ctx.strokeStyle = c; ctx.lineWidth = 1.2; line3(q, f); ctx.setLineDash([]);
      ctx.lineWidth = 3; ctx.globalAlpha = 0.6; line3(d, q); ctx.globalAlpha = 1;
      ctx.beginPath(); ctx.arc(q.x, q.y, 9, 0, 2 * PI); ctx.fillStyle = c; ctx.fill(); ctx.strokeStyle = '#fff'; ctx.lineWidth = 2.5; ctx.stroke();
      ctx.fillStyle = '#fff'; ctx.font = 'bold 11px system-ui'; ctx.textAlign = 'center'; ctx.textBaseline = 'middle'; ctx.fillText(l, q.x, q.y + 0.5);
    }
    ctx.restore();
    // plots: tool error and shoulder torque over time
    ctx.fillStyle = '#f4f3ef'; ctx.fillRect(0, h3, Wc, plotH);
    if (any) {
      const tMax = Math.ceil(any.st[1] * 0.01), half = (Wc - 24) / 2;
      const eMax = Math.max(5, ...order.map(m => this.res[m].st[2] * 1000)) * 1.05;
      plot(8, h3 + 4, half, plotH - 10, 'tool position error [mm]', order.map(m => ({ data: this.res[m].err.map(v => v * 1000), stride: 1, off: 0, color: colorOf(m), width: m === focus() ? 2.2 : 1.3 })), tMax, 0, eMax, fi * 0.01);
      // shoulder torque; the y range follows the data, the limit shows when it is near
      const lim = any.lim[1];
      let lo = 0, hi = 0;
      for (const m of order) { const t = this.res[m].tau; for (let i = 1; i < t.length; i += 6) { lo = Math.min(lo, t[i]); hi = Math.max(hi, t[i]); } }
      const pad = Math.max(5, (hi - lo) * 0.15);
      lo = Math.max(-lim * 1.05, lo - pad); hi = Math.min(lim * 1.05, hi + pad);
      plot(16 + half, h3 + 4, half, plotH - 10, `shoulder torque τ₂ [N·m] · limit ±${lim.toFixed(0)}`, order.map(m => ({ data: this.res[m].tau, stride: 6, off: 1, color: colorOf(m), width: m === focus() ? 2.2 : 1.3 })), tMax, lo, hi, fi * 0.01, [lim, -lim].filter(v => v >= lo && v <= hi));
    }
  },
  handles() { return []; },
  pointer(type, e) {
    const r = cv.getBoundingClientRect(), px = e.clientX - r.left, py = e.clientY - r.top;
    const hit = () => [sc.pick, sc.place].find(p => { const q = P3([p.x, p.y, p.z]); return hypot(q.x - px, q.y - py) < 16; });
    if (type === 'down') {
      cv.setPointerCapture(e.pointerId);
      const h = C3 && hit();
      this.drag = h ? { h, px, py, z: h.z } : { px, py, yaw: cam.yaw, pitch: cam.pitch };
      if (h) { this.gen++; pool.cancel('dyn'); this.ref = null; this.res = {}; this.pend = {}; this.batch = null; this.planning = null; this.moveTarget(h); }
      return true;
    }
    const d = this.drag;
    if (type === 'move') {
      if (!d) { cv.style.cursor = C3 && hit() ? 'grab' : 'move'; return true; }
      if (!d.h) {
        cam.yaw = d.yaw - (px - d.px) * 0.008;
        cam.pitch = Math.min(1.45, Math.max(0.05, d.pitch + (py - d.py) * 0.006));
        return true;
      }
      if (e.shiftKey) {
        const depth = P3([d.h.x, d.h.y, d.h.z]).z;
        d.h.z = Math.min(1.4, Math.max(0.03, d.z - (py - d.py) * depth / C3.F));
      } else {
        d.z = d.h.z; d.py = py;
        const w = rayToPlane(px, py, d.h.z);
        if (w) { d.h.x = Math.min(1.15, Math.max(-1.15, w[0])); d.h.y = Math.min(1.15, Math.max(-1.15, w[1])); }
      }
      this.moveTarget(d.h);
      return true;
    }
    // up / cancel
    if (d?.h) { this.drag = null; this.replan(); } else this.drag = null;
    return true;
  },
  moveTarget(h) {
    const now = performance.now();
    if (this.lastIk && now - this.lastIk < 60) return; // IK on the page: keep dragging smooth
    this.lastIk = now;
    const ok = W.arm3_ik(h.x, h.y, h.z, ...h.dir, 1);
    this.ghostOk = !!ok; this.ghost = ok ? buf(1) : this.ghost;
    if (!ok) this.ghost = null;
    this.stats();
  },
  wheel(e) { cam.dist = Math.min(7, Math.max(1.3, cam.dist * Math.exp(e.deltaY * 0.001))); },
  onEdit() { this.replan(); },
  onSelect() { this.sim(); this.stats(); },
  help: `A 6-axis arm moves a payload from <b>P</b> to <b>D</b>. RRT-Connect plans one collision-free joint path; each ticked <b>controller</b> then drives the <b>same reference</b> in a 1 kHz torque simulation whose dynamics come from <b>recursive Newton-Euler (RNE)</b>.<br><b>Drag</b> to orbit, <b>wheel</b> to zoom, <b>drag P / D</b> to move a target (<b>Shift</b>: up / down). Raise the speed or the payload, or hide the payload from the model, and watch PD sag and lag.`,
  legend: [['rgba(29,36,51,0.45)', 'reference tool path'], ['#cbd5e1', 'reference pose'], ['#f59e0b', 'payload'], ['rgba(220,38,38,0.6)', 'torque limit']],
};

const TASKS = { path: pathT, car: carT, local: localT, multi: multiT, ops: opsT, clean: cleanT, arm: armT, dyn: dynT };
const T = () => TASKS[task];

// ------------------------------------------------------------------ pointer interaction
let drag = null;
function hitHandle(w) {
  let best = null, bd = 14 / view.s;
  for (const h of T().handles()) { const d = hypot(h.x - w.x, h.y - w.y); if (d < bd) { bd = d; best = h; } }
  return best;
}
const pt = e => {
  const r = cv.getBoundingClientRect(), px = e.clientX - r.left, py = e.clientY - r.top;
  view = panels[panelAt(px, py)] || panels[0];
  return toWorld(px, py);
};
cv.addEventListener('pointerdown', e => {
  if (T().pointer?.('down', e)) return;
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
    T().newObs?.(o);
    sc.obs.push(o); drag = { obs: o, from: w, panel: view };
    return;
  }
  const h = hitHandle(w);
  if (h) { drag = { handle: h, panel: view }; return; }
  if (w.x >= world.x0 && w.x <= world.x1 && w.y >= world.y0 && w.y <= world.y1) T().onClick?.(w);
});
cv.addEventListener('pointermove', e => {
  if (T().pointer?.('move', e)) return;
  const w = drag ? (() => { const r = cv.getBoundingClientRect(); view = drag.panel; return toWorld(e.clientX - r.left, e.clientY - r.top); })() : pt(e);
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
const endDrag = e => {
  if (T().pointer?.('up', e)) return;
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
cv.addEventListener('wheel', e => { if (T().wheel) { e.preventDefault(); T().wheel(e); } }, { passive: false });

// ------------------------------------------------------------------ UI wiring
const nav = $('tabs');
for (const [k, t] of Object.entries(TASKS)) {
  const b = document.createElement('button'); b.textContent = t.label; b.dataset.task = k;
  b.onclick = () => setTask(k); nav.appendChild(b);
}
function writeHash() {
  const ch = choice[task];
  history.replaceState(null, '', `#${task}/${ch.env}/${ch.sel.join(',')}`);
}
function renderMethods() {
  const t = T(), ch = choice[task];
  $('methods').innerHTML = t.methods.map(([name], i) =>
    `<label class="m${i === ch.focus ? ' focus' : ''}" data-m="${i}"><input type="checkbox" ${ch.sel.includes(i) ? 'checked' : ''}>` +
    `<span class="dot" style="background:${colorOf(i)}"></span><span class="name">${name}</span></label>`).join('');
  $('methods').querySelectorAll('label.m').forEach(l => {
    const m = +l.dataset.m, cb = l.querySelector('input');
    cb.onchange = () => toggleMethod(m, cb.checked);
    l.querySelector('.name').onclick = e => { e.preventDefault(); if (!ch.sel.includes(m)) toggleMethod(m, true); else setFocus(m); };
  });
  $('about').innerHTML = `<b style="color:${colorOf(ch.focus)}">${t.methods[ch.focus][0]}</b>: ${t.methods[ch.focus][1]}`;
}
function toggleMethod(m, on) {
  const t = T(), ch = choice[task];
  if (on) {
    // methods for different jobs (coverage vs patrol) are not compared with each other
    if (t.groups) { const g = t.groups.find(g => g.includes(m)); ch.sel = ch.sel.filter(x => g.includes(x)); }
    if (!ch.sel.includes(m)) ch.sel.push(m);
    ch.sel.sort((a, b) => a - b);
    ch.focus = m;
  } else {
    if (ch.sel.length === 1) { toast('keep at least one method'); renderMethods(); return; }
    ch.sel = ch.sel.filter(x => x !== m);
    if (ch.focus === m) ch.focus = ch.sel[0];
  }
  renderMethods(); writeHash();
  t.onSelect();
}
function setFocus(m) {
  choice[task].focus = m; renderMethods();
  const t = T();
  if (t === pathT) { pathT.animStart = performance.now(); pathT.raceStart = pathT.animStart + pathT.animDur; }
  if (t === carT) carT.replay();
  t.stats?.();
}
function fillSelect(sel, entries, value) {
  sel.innerHTML = entries.map(([v, l]) => `<option value="${v}">${l}</option>`).join('');
  sel.value = value;
}
function setTask(k) {
  task = k;
  const t = T();
  panelCount = () => (t.panels ? t.panels() : 1);
  choice[k] ||= { sel: t.defaults.slice(), focus: t.defaults[0], env: Object.keys(ENVS[k])[0] };
  nav.querySelectorAll('button').forEach(b => b.classList.toggle('on', b.dataset.task === k));
  document.querySelectorAll('aside section').forEach(s => s.classList.toggle('hidden', s.dataset.for !== k));
  fillSelect($('env'), Object.entries(ENVS[k]).map(([v, e]) => [v, e.label]), choice[k].env);
  $('parallel').parentElement.classList.toggle('hidden', !t.pend); // DWA and crowds step on the page
  $('editBox').classList.toggle('hidden', !!t.noEdit);
  cv.style.cursor = 'default';
  $('help').innerHTML = t.help;
  $('legend').innerHTML = t.legend.map(([c, l]) => `<span class="sw" style="background:${c}"></span><span>${l}</span>`).join('');
  renderMethods(); writeHash();
  loadScene();
}
$('env').onchange = () => { choice[task].env = $('env').value; writeHash(); loadScene(); };
$('allMethods').onclick = () => {
  const t = T(), ch = choice[task];
  const g = t.groups ? t.groups.find(g => g.includes(ch.focus)) : t.methods.map((_, i) => i);
  ch.sel = g.slice(); renderMethods(); writeHash(); t.onSelect();
};
$('oneMethod').onclick = () => { const ch = choice[task]; ch.sel = [ch.focus]; renderMethods(); writeHash(); T().onSelect(); };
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

bindRange('turnR', v => v.toFixed(1) + ' m');
$('turnR').addEventListener('change', () => carT.plan());
$('planCar').onclick = () => carT.plan();
$('replayCar').onclick = () => carT.replay();

bindRange('people'); bindRange('dwaSpeed', v => v + '×');
$('people').addEventListener('change', () => { localT.touchedPeople = true; localT.spawnPeople(); });
$('dwaPause').onclick = e => { localT.paused = !localT.paused; e.target.textContent = localT.paused ? 'Resume' : 'Pause'; };
$('dwaReset').onclick = () => localT.reset();
$('dwaShuffle').onclick = () => localT.spawnPeople();

bindRange('crowdN'); bindRange('crowdSpeed', v => v + '×');
$('crowdStart').onclick = () => multiT.restart();
$('crowdScen').onchange = () => multiT.restart();
$('crowdN').addEventListener('change', () => multiT.restart());
$('crowdPause').onclick = e => { multiT.paused = !multiT.paused; e.target.textContent = multiT.paused ? 'Resume' : 'Pause'; };

bindRange('opsN'); bindRange('opsPeople'); bindRange('opsCap'); bindRange('opsSpeed', v => v + '×');
for (const id of ['opsN', 'opsPeople', 'opsCap']) $(id).addEventListener('change', () => opsT.restart());
$('opsStart').onclick = () => opsT.restart();
$('opsPause').onclick = e => { opsT.paused = !opsT.paused; e.target.textContent = opsT.paused ? 'Resume' : 'Pause'; };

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

bindRange('dSpeed', v => v + ' rad/s'); bindRange('dLoad', v => v + ' kg'); bindRange('dWn', v => v + '/s'); bindRange('dPlay', v => v + '×');
bindRange('dIters'); bindRange('dSeed');
for (const id of ['dSpeed', 'dLoad', 'dWn']) $(id).addEventListener('change', () => dynT.sim());
$('dKnown').onchange = () => dynT.sim();
for (const id of ['dIters', 'dSeed']) $(id).addEventListener('change', () => dynT.replan());
$('dPlan').onclick = () => dynT.replan();
$('dReplay').onclick = () => { dynT.t0 = performance.now(); };

new ResizeObserver(() => fit()).observe($('stage'));
let lastStats = 0;
function frame(now) {
  const t = T();
  t.draw(now);
  // tick the ⏳ timers of methods still planning
  if (t.pend && Object.keys(t.pend).length && now - lastStats > 200) { lastStats = now; t.stats(); }
  requestAnimationFrame(frame);
}
$('parallel').onchange = e => pool.setLimit(e.target.checked ? THREADS : 1);
if (!pool.local) $('threads').textContent = `${THREADS} Web Workers`;

// deep link: #task/env/m1,m2,...  (old #dwa and #crowd links still work)
const OLD = { dwa: 'local', crowd: 'multi' };
let [hTask, hEnv, hSel] = location.hash.slice(1).split('/');
hTask = OLD[hTask] || hTask;
if (TASKS[hTask]) {
  const t = TASKS[hTask];
  let s = (hSel || '').split(',').filter(v => v !== '').map(Number).filter(v => v >= 0 && v < t.methods.length);
  if (t.groups && s.length) { const g = t.groups.find(g => g.includes(s[0])); s = s.filter(v => g.includes(v)); }
  if (!s.length) s = t.defaults.slice();
  choice[hTask] = { sel: [...new Set(s)].sort((a, b) => a - b), focus: s[0], env: ENVS[hTask][hEnv] ? hEnv : Object.keys(ENVS[hTask])[0] };
  setTask(hTask);
} else setTask('path');
requestAnimationFrame(frame);
