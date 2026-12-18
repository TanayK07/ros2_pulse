#!/usr/bin/env bash
# One logging_simulator run in the Autoware container: play the sample rosbag and record the CPU
# time of every process over the playback.
#   run_one.sh <out dir> <monitor: 0|1> <probe: 0|1> [bag rate]
# monitor=0 removes the one topic_state_monitor entry for /perception/obstacle_segmentation/pointcloud
# from autoware_component_state_monitor's topics.yaml; every other monitor stays.
set -o pipefail
OUT="$1"; MONITOR="$2"; PROBE="$3"; RATE="${4:-1.0}"
PULSE_SO=${PULSE_SO:-/pulse/install/ros2_pulse/lib/libros2_pulse.so}
DATA=${DATA:-/data}
rm -rf "$OUT"; mkdir -p "$OUT/pulse"; OUT=$(readlink -f "$OUT")
set +u; source /opt/autoware/setup.bash; set -u

# The launch takes topics.yaml from autoware_system_launch, the package default in
# autoware_component_state_monitor is not used: change every copy that has the entry.
python3 - "$MONITOR" <<'PY'
import os, subprocess, sys, yaml
keep = sys.argv[1] == "1"
name = "obstacle_segmentation_pointcloud"
is_it = lambda t: t["args"]["node_name_suffix"] == name
paths = subprocess.run(["find", "-L", "/opt/autoware", "-path", "*component_state_monitor/topics.yaml*", "-type", "f"],
                       capture_output=True, text=True).stdout.split()
paths += subprocess.run(["find", "-L", "/opt/autoware", "-path", "*component_state_monitor/config/topics.yaml*", "-type", "f"],
                        capture_output=True, text=True).stdout.split()
changed = 0
for path in sorted({p for p in paths if p.endswith(".yaml")}):
    orig = path + ".orig"
    if not os.path.exists(orig):
        open(orig, "w").write(open(path).read())
    topics = yaml.safe_load(open(orig))
    if not any(map(is_it, topics)):
        continue
    if os.path.islink(path):
        os.unlink(path)
    yaml.safe_dump([t for t in topics if keep or not is_it(t)], open(path, "w"), sort_keys=False)
    changed += 1
    print("topics.yaml:", path, "kept" if keep else "entry removed")
sys.exit(changed == 0)
PY
[ $? = 0 ] || { echo "no topics.yaml with the entry"; exit 1; }

ENV=(env)
if [ "$PROBE" = 1 ]; then
  ENV+=("LD_PRELOAD=$PULSE_SO" "ROS_TOPIC_STATS_OUTPUT_DIR=$OUT/pulse" ROS_TOPIC_STATS_FORMAT=jsonl
        ROS_TOPIC_STATISTICS_PUBLISH_PERIOD=1)
fi
setsid "${ENV[@]}" ros2 launch autoware_launch logging_simulator.launch.xml \
  map_path:="$DATA/maps/sample-map-rosbag" vehicle_model:=sample_vehicle sensor_model:=sample_sensor_kit \
  rviz:=false ${LAUNCH_ARGS:-} > "$OUT/launch.log" 2>&1 &
LAUNCH=$!
sleep "${WARMUP:-45}"

HERE=$(dirname "$(readlink -f "$0")")
[ -n "${SIZE_PROBE:-}" ] && { python3 "$HERE/cloud_size.py" > "$OUT/cloud_size.txt" 2>&1 & }
# The condition has to be what it says: the first version of this benchmark edited a file the launch
# does not read, and compared the monitor with itself.
loaded=$(grep -c "Loaded node '/system/topic_state_monitor_obstacle_segmentation_pointcloud'" "$OUT/launch.log")
if [ "$loaded" != "$MONITOR" ]; then
  echo "run_one.sh: monitor=$MONITOR, but the node was loaded $loaded times"; kill -KILL -- "-$LAUNCH"; exit 1
fi
python3 "$HERE/snapshot.py" > "$OUT/before.json"
ros2 bag play "$DATA/recordings/bags/sample-rosbag" -r "$RATE" > "$OUT/bag.log" 2>&1
python3 "$HERE/snapshot.py" > "$OUT/after.json"
printf '{"monitor":%s,"probe":%s,"rate":%s}\n' "$MONITOR" "$PROBE" "$RATE" > "$OUT/meta.json"
kill -INT -- "-$LAUNCH" 2>/dev/null
for _ in $(seq 20); do kill -0 "$LAUNCH" 2>/dev/null || break; sleep 1; done
kill -KILL -- "-$LAUNCH" 2>/dev/null; wait "$LAUNCH" 2>/dev/null
exit 0
