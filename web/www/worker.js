// Planner thread: its own WebAssembly instance of the module the page compiled.
// The page sends {module} once, then jobs; each reply carries the result and
// the compute time measured in this thread.
import { runner } from './planners.js';

let run = null;
self.onmessage = async e => {
  const d = e.data;
  if (d.module) {
    run = runner((await WebAssembly.instantiate(d.module, {})).exports);
    self.postMessage({ ready: true });
    return;
  }
  const t0 = performance.now();
  let result = null, error = null;
  try { result = run(d); } catch (err) { error = String(err); }
  const ms = performance.now() - t0;
  const transfer = result ? Object.values(result).filter(v => v instanceof Float64Array).map(v => v.buffer) : [];
  self.postMessage({ id: d.id, result, ms, error }, transfer);
};
