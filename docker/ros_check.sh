#!/bin/bash
# Verifies the ROS 1 tools were built and run (they print their cmdline help).
source /opt/ros/melodic/setup.bash; source /ws/devel/setup.bash
export ROS_MASTER_URI=${ROS_MASTER_URI:-http://localhost:11426}
ok=0; n=0
for t in img_recorder livox_map_simu livox_map_real bag_extractor liv_map_cam_recorder; do
  n=$((n+1)); f=/ws/devel/lib/livox_cam_tools/$t
  if [ -x "$f" ]; then ok=$((ok+1)); echo "[ros] built: $t"; else echo "[ros] MISSING: $t"; fi
done
echo "--- liv_map_cam_recorder --help ---"
timeout 10 /ws/devel/lib/livox_cam_tools/liv_map_cam_recorder --help 2>&1 | head -20
echo "--- bag_extractor --help ---"
timeout 10 /ws/devel/lib/livox_cam_tools/bag_extractor --help 2>&1 | head -20
[ $ok -eq $n ] && echo "[ros] RESULT: PASS ($ok/$n executables)" || echo "[ros] RESULT: FAIL ($ok/$n executables)"
