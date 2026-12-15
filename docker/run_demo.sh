#!/bin/bash
# F-LOAM KITTI odometry demo: fetch one KITTI odometry sequence (Velodyne scans only, public KITTI
# raw-data mirror) if not present, run F-LOAM on it headless, evaluate with the KITTI metric.
#   env: SEQ (default 04), MAX_FRAMES (default 0 = all), FLOAM_DATA (data dir, default /data),
#        FLOAM_OUT (results dir, default: a fresh temporary directory), MAX_TERR (PASS threshold, % , default 2.0)
set -eo pipefail
source /opt/ros/noetic/setup.bash
source /catkin_ws/devel/setup.bash

SEQ=${SEQ:-04}
MAX_FRAMES=${MAX_FRAMES:-0}
MAX_TERR=${MAX_TERR:-2.0}
export FLOAM_DATA=${FLOAM_DATA:-/data}
export FLOAM_OUT=${FLOAM_OUT:-$(mktemp -d)}
mkdir -p "$FLOAM_OUT"

if [ ! -f "$FLOAM_DATA/$SEQ/poses.txt" ] || [ -z "$(ls "$FLOAM_DATA/$SEQ/velodyne" 2>/dev/null)" ]; then
    python3 /catkin_ws/src/floam/docker/fetch_kitti.py --seq "$SEQ" --out "$FLOAM_DATA" --max-frames "$MAX_FRAMES"
fi

roslaunch /catkin_ws/src/floam/docker/floam_kitti.launch data_dir:="$FLOAM_DATA/$SEQ" \
    out_file:="$FLOAM_OUT/floam_poses.txt" max_frames:="$MAX_FRAMES" 2>&1 | tee "$FLOAM_OUT/floam.log"

echo "[demo] F-LOAM timing: $(grep -o 'average odom estimation time [0-9.]* ms' "$FLOAM_OUT/floam.log" | tail -1)"
python3 /catkin_ws/src/floam/docker/eval_kitti.py "$FLOAM_DATA/$SEQ" "$FLOAM_OUT/floam_poses.txt" | tee "$FLOAM_OUT/eval.txt"

terr=$(sed -n 's/.*KITTI translational error \([0-9.]*\) %.*/\1/p' "$FLOAM_OUT/eval.txt")
dropped=$(sed -n 's/.*scans, \([0-9]*\) without odometry.*/\1/p' "$FLOAM_OUT/floam.log" | tail -1)
if [ -n "$terr" ] && [ "${dropped:-1}" = "0" ] && awk -v t="$terr" -v m="$MAX_TERR" 'BEGIN{exit !(t < m)}'; then
    echo "[demo] RESULT: PASS (KITTI seq $SEQ, translational error $terr % < $MAX_TERR %, 0 scans without odometry)"
else
    echo "[demo] RESULT: FAIL (translational error '${terr}' %, scans without odometry '${dropped}')"
    exit 1
fi
