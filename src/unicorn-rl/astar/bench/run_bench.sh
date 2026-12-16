#!/usr/bin/env bash
# Closed-loop bench for the team's A* (see osc_lab.rs): builds it against $UR_RACESTACK's crates in a cache folder
# (the ur-racestack checkout is not touched), runs the given conditions on a map and prints bench_metrics.py's table.
#   src/unicorn-rl/astar/bench/run_bench.sh [map] -- name "ENV=... ENV=..." [name "ENV=..."] ...
# e.g.  run_bench.sh map_1127_1959 -- clean "OBST=14.3,0,0.15" wheels "OBST=14.3,0,0.15 SELF=1 TF_XY=0.02 TF_YAW=0.2"
# env of a condition: see osc_lab.rs (DUR, VMAX, OBST, TF_XY, TF_YAW, SELF, P planner params, M obstacle map params)
set -e
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
UR="${UR_RACESTACK:-$HOME/ur-racestack}"
WS="${UNICORN_WS:-$(cd "$HERE/../../../.." && pwd)}"
MAP="${1:-map_1127_1959}"; shift || true
[ "${1:-}" = "--" ] && shift
[ -f "$HOME/.cargo/env" ] && . "$HOME/.cargo/env"
B="$HOME/.cache/unicorn_astar_bench"
mkdir -p "$B/src" "$B/out"
cat > "$B/Cargo.toml" <<TOML
[package]
name = "astar-bench"
version = "0.1.0"
edition = "2021"

[[bin]]
name = "osc_lab"
path = "src/main.rs"

[dependencies]
serde_json = "1"
unicorn-core = { path = "$UR/crates/unicorn-core" }
unicorn-astar = { path = "$UR/team/crates/unicorn-astar" }
unicorn-obsmap = { path = "$UR/team/crates/unicorn-obsmap" }
TOML
cp "$HERE/osc_lab.rs" "$B/src/main.rs"
[ -f "$B/Cargo.lock" ] || cp "$UR/Cargo.lock" "$B/Cargo.lock"
cargo build --release --quiet --manifest-path "$B/Cargo.toml"
G="$WS/maps/$MAP/grid/$MAP.yaml"
W="$WS/maps/$MAP/raceline/global_waypoints.json"
files=()
while [ $# -ge 2 ]; do
  name=$1; envs=$2; shift 2
  env $envs "$B/target/release/osc_lab" "$G" "$W" "$B/out/$name.jsonl" &
  files+=("$B/out/$name.jsonl")
done
wait
python3 "$HERE/bench_metrics.py" "${files[@]}"
