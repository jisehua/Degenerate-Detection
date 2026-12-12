#!/bin/bash
# Runs the headless degeneracy-detection demo and prints "[demo] RESULT: PASS|FAIL".
set -o pipefail
source /opt/ros/noetic/setup.bash
source /catkin_ws/devel/setup.bash
LOG=/tmp/demo.log
roslaunch degeneracy_detection demo.launch "$@" 2>&1 | tee "$LOG"
echo "---- degeneracy factors written by the align node (save_path) ----"
cat /tmp/degeneracy_factor.txt 2>/dev/null
if grep -q "\[demo\] RESULT: PASS" "$LOG"; then exit 0; fi
grep -q "\[demo\] RESULT:" "$LOG" || echo "[demo] RESULT: FAIL"
exit 1
