#!/usr/bin/env bash
# Task 2 helper: install the modified rmu_gazebo_simulator launch files that add
# the `tf_profile:=reduced` option. Works on the already-built workspace, no
# colcon rebuild needed (launch files are plain Python in share/).
#
# Usage:  bash smbu_nav_tasks/scripts/apply_sim_tf_overlay.sh [WS=/home/zwz/smbu_disk/smbu_ws]
set -euo pipefail

WS="${1:-/home/zwz/smbu_disk/smbu_ws}"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OVERLAY="$HERE/sim_overlay/pb2027_rmu_gazebo_simulator/rmu_gazebo_simulator/launch"
INSTALL_LAUNCH="$WS/install/rmu_gazebo_simulator/share/rmu_gazebo_simulator/launch"

if [ ! -d "$INSTALL_LAUNCH" ]; then
  echo "[error] not found: $INSTALL_LAUNCH" >&2
  exit 1
fi

install_pair() {
  local dst_dir="$1"
  cp -v "$OVERLAY/bringup_sim.launch.py" "$dst_dir/bringup_sim.launch.py"
  cp -v "$OVERLAY/spawn_robots.launch.py" "$dst_dir/spawn_robots.launch.py"
  python3 -m py_compile "$dst_dir/bringup_sim.launch.py" "$dst_dir/spawn_robots.launch.py"
}

# 1) installed share (what `ros2 launch` actually executes)
mkdir -p "$WS/install/.task2_upstream_backup"
for f in bringup_sim.launch.py spawn_robots.launch.py; do
  if [ ! -f "$WS/install/.task2_upstream_backup/$f" ]; then
    cp -v "$INSTALL_LAUNCH/$f" "$WS/install/.task2_upstream_backup/$f"
  fi
done
install_pair "$INSTALL_LAUNCH"

# 2) source tree, if present (keeps the change after a rebuild)
SRC_LAUNCH="$(find "$WS/src" -type d -path "*pb2027_rmu_gazebo_simulator*/rmu_gazebo_simulator/launch" 2>/dev/null | head -n 1 || true)"
if [ -n "$SRC_LAUNCH" ]; then
  install_pair "$SRC_LAUNCH"
else
  echo "[warn] simulator source launch dir not found under $WS/src (only install share updated)"
fi

# 3) Navigation params (pb2025_nav_bringup/config/simulation/nav2_params.yaml):
#    a) Task 3: waypoint_follower must stop in place and stop the route when a waypoint fails.
#       Upstream ships stop_on_failure: false; the overlay sets it to true.
#    b) Task 3 robustness: the upstream omni PID controller clamps the approach speed to
#       min_approach_linear_velocity (0.5 m/s). Because SimpleGoalChecker latches success as
#       soon as the base enters xy_goal_tolerance (0.15 m) regardless of speed, the robot kept
#       pushing through each waypoint at >= 0.5 m/s and coasted 0.2-0.6 m past it (observed:
#       task3 run 1 waypoint 2 err 0.30 m, run 2 waypoint 3 err 0.64 m). Lowering the clamp to
#       0.05 m/s lets the controller's own distance-scaled velocity slow the base down near the
#       goal; the controller/planner modules themselves are unmodified.
#    The overlay file is upstream nav2_params.yaml with only these two lines changed.
NAV_OVERLAY="$HERE/sim_overlay/pb2025_nav_bringup/config/simulation/nav2_params.yaml"
install_nav_params() {
  local dst="$1" backup="$2"
  [ -f "$dst" ] || return 0
  if [ ! -f "$backup" ]; then
    cp -v "$dst" "$backup"
  fi
  cp -v "$NAV_OVERLAY" "$dst"
}

NAV_INSTALL="$WS/install/pb2025_nav_bringup/share/pb2025_nav_bringup/config/simulation/nav2_params.yaml"
install_nav_params "$NAV_INSTALL" "$WS/install/.task2_upstream_backup/nav2_params.yaml.simulation"
NAV_SRC="$(find "$WS/src" -type f -path "*pb2025_nav_bringup/config/simulation/nav2_params.yaml" 2>/dev/null | head -n 1 || true)"
install_nav_params "$NAV_SRC" "$WS/install/.task2_upstream_backup/nav2_params.yaml.simulation.src"

grep -n "min_approach_linear_velocity\|stop_on_failure" "$NAV_INSTALL" 2>/dev/null || true

echo "[ok] tf_profile overlay applied; upstream copies kept in $WS/install/.task2_upstream_backup"
