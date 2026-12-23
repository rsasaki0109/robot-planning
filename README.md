# robo-planning

Motion planning algorithms organised by **task** and **robot type**, in deterministic
Rust with no required dependencies. Companion of
[robo-control](https://github.com/rsasaki0109/robot-control), which simulates each
robot body (wheeled, legged, humanoid, arm, drone) tracking these plans with
different controllers.

ロボットのタスク（ゴール到達・充電・掃除・巡回・追従・駐車・ピック&プレース）ごとに
使い分けられる経路計画アルゴリズム集です。

![robo-planning hero](docs/media/hero.gif)

**▶ Play in the browser: [rsasaki0109.github.io/robot-planning](https://rsasaki0109.github.io/robot-planning/)** — tick several methods and compare them on the same course for eight tasks (path planning, car parking, DWA among people, multi-robot, unattended fleet, cleaning & patrol, robot arm, 3D arm dynamics), compiled to WebAssembly ([web/](web/)).
同じコースで複数の手法を Web Worker で並列に計画し、同時に走らせて比べられます。障害物やスタート・ゴールも動かせます。6軸アームの 3D 動力学シミュレーション（RNE）では、同じ軌道を PD・重力補償・RNE フィードフォワード・計算トルク法で追従させて比べられます。

## Gallery by task

| | |
|:---:|:---:|
| ![goal reaching](docs/media/goal_reaching.gif) | ![charging](docs/media/charging.gif) |
| **Goal reaching**: Dijkstra / A* expand cells, RRT / RRT* grow trees, then each robot drives its path | **Charging**: choose the charger with the cheapest A* path, approach the pre-dock pose, dock straight and aligned |
| ![cleaning](docs/media/cleaning.gif) | ![patrol](docs/media/patrol.gif) |
| **Cleaning**: boustrophedon coverage sweeps linked by A* transfers | **Patrol**: visiting order by nearest neighbour + 2-opt over A* costs |
| ![follow](docs/media/follow.gif) | ![parking](docs/media/parking.gif) |
| **Following a moving target**: A* replanning at 2 Hz | **Parking**: Hybrid A* for a car with a 4 m turning radius |
| ![pick and place](docs/media/pick_place.gif) | ![parallel parking](docs/media/parallel_parking.gif) |
| **Pick and place**: collision-aware IK + joint-space RRT-Connect for a 3-link arm | **Parallel parking**: Hybrid A* with reversing and Reeds-Shepp analytic shots (red = reverse) |
| ![multi-robot rvo](docs/media/multi_robot_rvo.gif) | ![multi-robot prioritized](docs/media/multi_robot_prioritized.gif) |
| **Many robots, decentralised**: 10 robots swap across a circle around an obstacle with sampled reciprocal velocity obstacles and a pass-on-the-right preference; no contact | **Many robots, centralised**: 4 AMRs cross the warehouse with prioritized space-time A* (cells and edge swaps reserved in priority order) |
| ![operations](docs/media/operations.gif) | |
| **Unattended fleet** (`mission`): robot 0 goes charging when its energy budget runs out, hits an invisible glass partition on the way, recovers and posts it; robot 1 backs out of an aisle blocked by a pallet, reroutes on robot 0's report and gives way head-on. Chargers are claimed so the two never race for one dock | |

```bash
cargo run --release --features render --example task_gallery            # all GIFs -> out/tasks/
cargo run --release --features render --example task_gallery parking    # just one
cargo run --release --example planner_gallery                           # SVG figures + table -> out/planning/
cargo run --release --example fleet_ops                                 # unattended fleet: operator console
cargo run --release --example fleet_ops -- --json                       # same, one JSON object per event
```

## Which planner for which task?

| Task | Robot | Module | Algorithms |
|---|---|---|---|
| Goal reaching | AMR / diff drive / holonomic | `grid` | Dijkstra, A*, weighted A*, Theta* (any-angle), line-of-sight pruning |
| Goal reaching in any C-space | point robot, arm joints, ... | `sampling` | RRT, RRT*, RRT-Connect, PRM, shortcut smoothing |
| Charging / docking | diff drive | `docking` | charger choice by path cost, pre-dock pose, aligned final approach |
| Cleaning / mowing / inspection | diff drive | `coverage` | boustrophedon coverage, coverage ratio |
| Patrol / delivery rounds | any mobile robot | `tour` | nearest neighbour + 2-opt over A* costs |
| Parking / on-road manoeuvres | car-like | `dubins`, `reeds_shepp`, `hybrid_astar` | Dubins curves, Reeds-Shepp curves (forward and reverse), Hybrid A* with optional reversing and Dubins / Reeds-Shepp analytic expansion |
| Fleets / crowds | many mobile robots | `multi_robot` | sampled reciprocal velocity obstacles (decentralised), prioritized space-time A* (centralised) |
| Pick and place | planar serial arm | `arm` | FK, Jacobian, DLS IK, collision-aware IK, joint-space `StateSpace` |
| Pick and place with dynamics | 6-axis spatial arm | `arm3d` | DH kinematics, recursive Newton-Euler (RNE) inverse dynamics, forward dynamics, 3D collision checking, PD / gravity-compensated / feed-forward / computed-torque control simulation |
| Unattended operation | any mobile robot / fleet | `mission`, `battery`, `recovery`, `events` | return-to-charger from a path-distance energy budget (+ one-leg look-ahead), dock / charge / undock / resume, charger reservation, dead-end detection and reverse back-out, no-progress detection with an escalating recovery ladder, robot-robot give-way, notifications (severity, JSON, throttling) and a fleet blackboard for shared obstacle reports |
| Reactive local avoidance | diff drive | `dwa` | Dynamic Window Approach; `plan_with_movers` checks each rollout step against constant-velocity predictions of moving discs (people, carts) |
| Turning paths into references | all | `trajectory` | cubic / arc-length splines, quintic polynomials, trapezoidal profiles, curvature- and accel-limited time-parameterisation, joint trajectories |
| Benchmarks | all | `scenes` | warehouse (AMR), parking lot (car), forest (quadrotor x-z), arm work cell |

Sampling planners are generic over the `StateSpace` trait, so a new robot only
needs `sample / distance / interpolate / is_valid`.

| | |
|:---:|:---:|
| ![](docs/media/warehouse_all.svg) | ![](docs/media/arm_rrt_connect.svg) |
| All warehouse planners overlaid (`planner_gallery`) | Arm sweep along the joint-space plan |

## Unattended operation / 実運用機能

**▶ [Try it in the browser](https://rsasaki0109.github.io/robot-planning/#ops/far/0,3)**: compare operating policies side by side, and drop obstacles in front of the running robots.
ブラウザで運用方針を並べて比べられます。走行中のロボットの前に障害物を置くこともできます。

`mission::Fleet` runs the layer above the planners that keeps robots working without
an operator watching. 人が張り付かなくても動き続けるための運用レイヤです。

| Feature | How | Module |
|---|---|---|
| **Auto-return to charge** 充電スポットへの自動帰還 | every step: energy to reach the nearest charger = path distance (multi-source Dijkstra field, O(1) lookup) × safety factor + reserve; before each leg: can it do the leg *and* still get home? Docks aligned, charges to `resume_soc`, undocks in reverse and resumes at the interrupted goal; goes home after the last goal | `battery`, `grid::distance_field`, `docking` |
| **Charger queue** 充電器の予約と順番待ち | chargers are claimed on the fleet blackboard; when all are taken, robots wait at places that block neither docks, goals nor passages, lowest battery first. The expected wait counts in the energy budget, robots with nothing left to do clear the dock, even half charged if another one needs it more ([try it](https://rsasaki0109.github.io/robot-planning/#ops/shared/0,4)) | `events::Blackboard`, `docking::waiting_spots` |
| **Job sharing** 仕事の自動割り当て | with `auto_assign`, all goals form one pool, spread so that the last job is done as early as possible (insertion + moves and swaps over path distance, battery range and charging time) and again whenever something changes. A robot keeps the job it is driving to; the jobs of a stranded robot, or one it could not reach, go to the others ([try it](https://rsasaki0109.github.io/robot-planning/#ops/rush/0,6)) | `dispatch`, `mission::Fleet::add_job` |
| **People** 人への配慮 | slows down near people, predicts them a moment ahead and stops short of them; when somebody stays in the way it drives around them, but never further than the wait is worth, or makes room, and calls after a minute ([try it](https://rsasaki0109.github.io/robot-planning/#ops/people/0,7)) | `people`, `mission::Fleet::add_people` |
| **Dead ends** 袋小路からの脱出 | obstacles missing from the floor plan are mapped when the range sensor sees them; when the new plan turns back, a robot that needs room to turn reverses along its own trail to the first spot with `turn_clearance_m` | `recovery::{is_reversal, backout_path, is_cul_de_sac}` |
| **Stuck recovery** スタック回復 | no shortening of the remaining path for `stuck_window_s` (glass, low objects the sensor misses) → wait → back up, mark what the bumper touched, replan → back up further → skip the goal and request help | `recovery::{ProgressMonitor, RecoveryLadder}` |
| **Robots in each other's way** ロボット同士 | never drive into another robot; head-on, the higher id detours around the other (either one after a long standoff, anyone around a parked robot). Where there is no room for that, one backs out to the nearest place off the others' paths and lets them pass ([try it](https://rsasaki0109.github.io/robot-planning/#ops/corridor/0,5)) | `mission` |
| **Notify others** 他への通知 | every decision is an `Event` (info / warning / critical) with a message and a JSON line for MQTT / webhooks / log shippers; `MinSeverity` and `Throttle` shape what reaches a pager; obstacles one robot finds are posted to the blackboard and the others replan around them before getting there | `events` |

```rust
use robo_planning::events::{Callback, Event, MinSeverity, Severity, Throttle};
use robo_planning::mission::{Fleet, MissionConfig};
use robo_planning::{scenes, Pose2, Vec2};

let mut fleet = Fleet::new(scenes::ops_floor(), MissionConfig::default());
let goals = vec![Vec2::new(18.5, 10.5), Vec2::new(4.5, 1.0)];
fleet.add_robot(Pose2::new(2.0, 3.0, 0.0), goals, 0.6); // 60 % charged
// operator pager: warnings and up, one per kind per robot per 30 s
fleet.add_sink(Box::new(MinSeverity {
    min: Severity::Warning,
    inner: Throttle::new(Callback(|e: &Event| println!("{}", e.to_json())), 30.0),
}));
assert!(fleet.run(900.0));
assert_eq!(fleet.robots[0].reached(), 2);
```

```text
[   25.4s] robot 1 warning: dead end at (10.4, 4.8), backing out 3.5 m
[   28.6s] robot 0 warning: battery 35%, returning to charge
[   32.6s] robot 0 warning: no progress for 3 s at (17.2, 1.3)
[   37.6s] robot 0 warning: recovery #2: back up 0.5 m and replan
[   37.6s] robot 1 info: rerouted, area reported by robot 0
[   61.1s] robot 0 info: docked at charger 0
```

## Features

- default: planners only, no dependencies.
- `render`: raster drawing (`tiny-skia`) and animated GIF output (`gif`) in `robo_planning::render`, also used by robo-control.

## Development

```bash
cargo fmt --all
cargo clippy --all-targets --all-features -- -D warnings
cargo test --all-features
```

All randomness comes from a seeded `rng::Rng`, so every planner and GIF is reproducible.

The hero GIF at the top tiles the gallery GIFs in `docs/media/` (needs Pillow; see the
script's docstring for the arguments):

```bash
python3 scripts/hero_gif.py docs/media/hero.gif "TITLE" docs/media/a.gif:"Caption" ...
```

## License

MIT OR Apache-2.0
