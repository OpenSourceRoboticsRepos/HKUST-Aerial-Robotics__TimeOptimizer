#!/usr/bin/env bash
# Headless TimeOptimizer demo: launch the paper's clean demo (waypoints from traj.json),
# let it publish the re-timed commands until the trajectory is finished, then check the
# dumped commands (velocity/acceleration limits, waypoints, duration) and cross-check the
# SOCP with Clarabel and SCS.
#   env: ROS_MASTER_PORT (default 11311), TRAJ_JSON (default package traj.json),
#        MAX_VEL (4.0), MAX_ACC (3.0), D_S (0.1)
set -eo pipefail
source /opt/ros/noetic/setup.bash
source /ws/devel/setup.bash
PORT=${ROS_MASTER_PORT:-11311}
export ROS_MASTER_URI=http://localhost:${PORT}
export ROS_HOME=/tmp/ros_home
MAX_VEL=${MAX_VEL:-4.0}; MAX_ACC=${MAX_ACC:-3.0}; D_S=${D_S:-0.1}
OUT=${OUT_DIR:-/tmp/timeopt_out}
mkdir -p "$OUT"
cp "${TRAJ_JSON:-$(rospack find time_optimizer)/traj.json}" "$OUT/traj.json"
export TIMEOPT_SOCP_DUMP="$OUT/socp.txt"
LOG="$OUT/demo.log"

echo "[demo] waypoints: $(tr -d '\n' < "$OUT/traj.json")  max_vel=$MAX_VEL max_acc=$MAX_ACC d_s=$D_S"
roslaunch -p "$PORT" /docker/headless_demo.launch pkg_path:="$OUT" max_vel:="$MAX_VEL" max_acc:="$MAX_ACC" d_s:="$D_S" > "$LOG" 2>&1 &
LPID=$!
# wait for the optimizer to finish (or fail)
for i in $(seq 1 120); do
  grep -q "now start publishing commands\|temporal optimization fail" "$LOG" && break
  sleep 0.5
done
# wait until the trajectory has been fully published (time.txt stops growing)
prev=-1
for i in $(seq 1 300); do
  grep -q "temporal optimization fail" "$LOG" && break
  sleep 1
  cur=$(wc -l < "$OUT/time.txt" 2>/dev/null || echo 0)
  [ "$cur" -gt 0 ] && [ "$cur" = "$prev" ] && break
  prev=$cur
done
kill -INT $LPID 2>/dev/null || true; wait $LPID 2>/dev/null || true
grep -v "^\s*$" "$LOG" | grep -i "TimeOptimizer DEMO\|mosek-shim\|error\|fail" || true
if ! grep -q "now start publishing commands" "$LOG"; then echo "[demo] RESULT: FAIL (optimizer did not succeed)"; exit 1; fi
OBJ=$(grep -o "primal obj=[0-9.eE+-]*" "$LOG" | head -1 | cut -d= -f2)
rc=0
python3 /docker/verify_socp.py "$TIMEOPT_SOCP_DUMP" || rc=1
python3 /docker/check_demo.py "$OUT" "$OUT/traj.json" "$MAX_VEL" "$MAX_ACC" "$OBJ" || rc=1
if [ $rc = 0 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; fi
exit $rc
