#!/bin/bash
# Run the upstream `align` node on a real rosbag (PointCloud2 on /velodyne_points or a remapped topic)
# and summarise the degeneracy factors it writes.
# Usage: run_bag.sh <bag> [topic=/velodyne_points] [rate=0.5] [duration_s=60] [resolution=2.0]
set -e
BAG=${1:?bag path}; TOPIC=${2:-/velodyne_points}; RATE=${3:-0.5}; DUR=${4:-60}; RES=${5:-2.0}
OUT=${SAVE_PATH:-/tmp/degeneracy_factor_bag.txt}
source /opt/ros/noetic/setup.bash
source /catkin_ws/devel/setup.bash
rm -f "$OUT"
roscore > /tmp/roscore.log 2>&1 &
until rostopic list > /dev/null 2>&1; do sleep 0.5; done
rosparam set resolution_value "$RES"
rosparam set save_path "$OUT"
rosrun degeneracy_detection align /velodyne_points:="$TOPIC" > /tmp/align.log 2>&1 &
sleep 2
rosbag play -q -r "$RATE" -u "$DUR" "$BAG" "$TOPIC:=$TOPIC"
sleep 5
NREG=$(grep -c "degeneracy_factor:" /tmp/align.log || true)
python3 - "$OUT" "$NREG" <<'PY'
import sys, numpy as np
v = np.loadtxt(sys.argv[1], ndmin=1) if open(sys.argv[1]).read().strip() else np.array([])
n = int(sys.argv[2])
print(f"[bag] registrations: {n}; negative factors written: {len(v)}")
if len(v):
    q = np.percentile(v, [0, 10, 50, 90, 100])
    print("[bag] D min/p10/median/p90/max: " + " / ".join(f"{x:.1f}" for x in q))
    print(f"[bag] RESULT: {'PASS' if n > 0 and len(v) >= 0.5 * n else 'FAIL'}")
else:
    print("[bag] RESULT: FAIL")
PY
kill %2 %1 2>/dev/null || true
