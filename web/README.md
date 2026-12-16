# robo-planning playground

Browser playground for the planners in this crate, compiled to WebAssembly
(no wasm-bindgen, no JavaScript build step): `src/lib.rs` exposes plain
`extern "C"` functions, `www/index.html` draws on a canvas.

Modes: grid and sampling planners (Dijkstra, A*, weighted A*, RRT, RRT*,
RRT-Connect, PRM) on an editable map, Hybrid A* car parking with draggable
poses, DWA among walking people, and a crowd of robots using reciprocal
velocity obstacles.

```bash
cd web
cargo build --release --target wasm32-unknown-unknown
cp target/wasm32-unknown-unknown/release/robo_planning_web.wasm www/
python3 -m http.server -d www 8000   # open http://localhost:8000
```

`.github/workflows/pages.yml` builds the same files and deploys them to GitHub
Pages from the default branch.
