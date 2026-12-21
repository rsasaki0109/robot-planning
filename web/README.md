# robo-planning playground

Browser playground for the planners in this crate, compiled to WebAssembly
(no wasm-bindgen, no JavaScript build step): `src/lib.rs` exposes plain
`extern "C"` functions, `www/index.html` draws on a canvas.

Eight tasks. Pick an environment, then tick several methods: they all run on
the **same course** and are drawn on top of each other in their own colours
(robots race along the paths at equal speed; the multi-robot and unattended fleet tasks show
one panel per method), with a results table per method. Deep links:
`#task/environment/methods`, e.g. `#path/maze/1,4,6`.

| Task | Methods | Environments |
|---|---|---|
| Path planning | Dijkstra, A*, weighted A*, greedy best-first, Theta*, RRT, RRT*, RRT-Connect, PRM | warehouse, maze, forest, narrow passage, bug trap, office, empty |
| Car parking | Hybrid A* forward / with reversing, Dubins curve, Reeds-Shepp curve | parallel parking, parking lot, garage, U-turn, narrow turns, open field |
| DWA + people | DWA straight to the goal, A* global + DWA local | plaza, corridor, office, bug trap |
| Multi-robot | RVO (decentralised), prioritized space-time A* (centralised) | open floor, pillar, doorway, warehouse, pillar grid |
| Unattended fleet | operating policies: everything on, no shared reports, no recovery, charge at a fixed 20 % | warehouse (blocked aisle + glass), long haul, office with closed doors |
| Cleaning & patrol | boustrophedon coverage, patrol by nearest neighbour + 2-opt, patrol in click order | living room, office, warehouse, empty room |
| Robot arm | RRT, RRT*, RRT-Connect, PRM in joint space (2-4 links) | pillar, shelf and box, clutter, low bar |
| 3D arm dynamics | PD, PD + gravity compensation, RNE feed-forward + PD, computed torque (RNE), tracking one RRT-Connect plan of a 6-axis arm in a 1 kHz torque simulation | over a wall, table to shelf, through a window, fast swing, between spheres |

Every map is editable (draw boxes and discs, erase); all ticked methods replan.

The unattended fleet task runs `mission::Fleet`: draw or erase an obstacle while
the robots are driving and they have to find out by themselves (lidar, bumping
into glass, or a report from another robot); click to send the nearest robot
another job. The panel lists the notifications of the focused policy.

The 3D task draws with a small perspective renderer on the 2D canvas (drag to
orbit, wheel to zoom, drag P / D, Shift for height). Its dynamics are the
crate's `arm3d` module: recursive Newton-Euler for inverse dynamics, the mass
matrix from one RNE call per column, semi-implicit Euler at 1 kHz with torque
limits. Payload, joint speed and bandwidth are adjustable, and the payload can
be hidden from the controllers' model.

The ticked methods plan **in parallel**: `www/worker.js` starts a pool of Web
Workers (one per spare core, up to 8), each with its own instance of the wasm
module the page compiled once, and `www/planners.js` runs one method per job.
Results appear as each method finishes, and the table compares the wall time
with the summed compute time (untick *Plan in parallel* to run them one after
another). While a start or goal is dragged, only the newest request per method
is kept. DWA, the multi-robot and the unattended fleet tasks step on the page itself.

```bash
cd web
cargo build --release --target wasm32-unknown-unknown
cp target/wasm32-unknown-unknown/release/robo_planning_web.wasm www/
python3 -m http.server -d www 8000   # open http://localhost:8000
```

`.github/workflows/pages.yml` builds the same files and deploys them to GitHub
Pages from the default branch.
