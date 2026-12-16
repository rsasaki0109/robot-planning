# robo-planning playground

Browser playground for the planners in this crate, compiled to WebAssembly
(no wasm-bindgen, no JavaScript build step): `src/lib.rs` exposes plain
`extern "C"` functions, `www/index.html` draws on a canvas.

Six tasks. Pick an environment, then tick several methods: they all run on
the **same course** and are drawn on top of each other in their own colours
(robots race along the paths at equal speed; the multi-robot task shows one
panel per method), with a results table per method. Deep links:
`#task/environment/methods`, e.g. `#path/maze/1,4,6`.

| Task | Methods | Environments |
|---|---|---|
| Path planning | Dijkstra, A*, weighted A*, greedy best-first, Theta*, RRT, RRT*, RRT-Connect, PRM | warehouse, maze, forest, narrow passage, bug trap, office, empty |
| Car parking | Hybrid A* forward / with reversing, Dubins curve, Reeds-Shepp curve | parallel parking, parking lot, garage, U-turn, narrow turns, open field |
| DWA + people | DWA straight to the goal, A* global + DWA local | plaza, corridor, office, bug trap |
| Multi-robot | RVO (decentralised), prioritized space-time A* (centralised) | open floor, pillar, doorway, warehouse, pillar grid |
| Cleaning & patrol | boustrophedon coverage, patrol by nearest neighbour + 2-opt, patrol in click order | living room, office, warehouse, empty room |
| Robot arm | RRT, RRT*, RRT-Connect, PRM in joint space (2-4 links) | pillar, shelf and box, clutter, low bar |

Every map is editable (draw boxes and discs, erase); all ticked methods replan.

The ticked methods plan **in parallel**: `www/worker.js` starts a pool of Web
Workers (one per spare core, up to 8), each with its own instance of the wasm
module the page compiled once, and `www/planners.js` runs one method per job.
Results appear as each method finishes, and the table compares the wall time
with the summed compute time (untick *Plan in parallel* to run them one after
another). While a start or goal is dragged, only the newest request per method
is kept. DWA and the multi-robot task step on the page itself.

```bash
cd web
cargo build --release --target wasm32-unknown-unknown
cp target/wasm32-unknown-unknown/release/robo_planning_web.wasm www/
python3 -m http.server -d www 8000   # open http://localhost:8000
```

`.github/workflows/pages.yml` builds the same files and deploys them to GitHub
Pages from the default branch.
