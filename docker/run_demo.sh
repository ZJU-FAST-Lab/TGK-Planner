#!/bin/bash
# Headless TGK-Planner benchmark: simulator + planner in the background, goal_benchmark.py in the foreground.
set -u
# shellcheck disable=SC1091
source /catkin_ws/devel/setup.bash
OUT="${TGK_OUT:-$(mktemp -d)}"
mkdir -p "$OUT"
export TGK_OUT="$OUT"
export ROS_LOG_DIR="$OUT/ros_log"

roslaunch --wait /catkin_ws/src/TGK-Planner/docker/tgk_headless.launch \
    vel_limit:="${VEL_LIMIT:-5.0}" acc_limit:="${ACC_LIMIT:-6.0}" replan_time:="${REPLAN_TIME:-0.02}" \
    obs_num:="${OBS_NUM:-150}" circle_num:="${CIRCLE_NUM:-0}" > "$OUT/roslaunch.log" 2>&1 &
LAUNCH_PID=$!
roscore -p 11311 > "$OUT/roscore.log" 2>&1 &
CORE_PID=$!

python3 /catkin_ws/src/TGK-Planner/docker/goal_benchmark.py
STATUS=$?

kill -INT "$LAUNCH_PID" 2>/dev/null
wait "$LAUNCH_PID" 2>/dev/null
kill -INT "$CORE_PID" 2>/dev/null
wait "$CORE_PID" 2>/dev/null
echo "[demo] logs and results in $OUT"
exit "$STATUS"
