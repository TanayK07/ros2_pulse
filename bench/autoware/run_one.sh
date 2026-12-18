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

CFG=$(ros2 pkg prefix --share autoware_component_state_monitor)/config/topics.yaml
[ -f "$CFG.orig" ] || cp -L "$CFG" "$CFG.orig"
python3 - "$CFG" "$MONITOR" <<'PY'
import os, sys, yaml
path, keep = sys.argv[1], sys.argv[2] == "1"
topics = yaml.safe_load(open(path + ".orig"))
name = "obstacle_segmentation_pointcloud"
assert sum(t["args"]["node_name_suffix"] == name for t in topics) == 1
if not keep:
    topics = [t for t in topics if t["args"]["node_name_suffix"] != name]
if os.path.islink(path):
    os.unlink(path)
yaml.safe_dump(topics, open(path, "w"), sort_keys=False)
PY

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

snap() { # pid, utime+stime in ticks, command line
  for s in /proc/[0-9]*/stat; do
    p=${s#/proc/}; p=${p%/stat}
    t=$(sed 's/^.*) //' "$s" 2>/dev/null | awk '{print $12+$13}') || continue
    c=$(tr '\0' ' ' < "/proc/$p/cmdline" 2>/dev/null | cut -c1-400)
    [ -n "$c" ] && printf '%s\t%s\t%s\n' "$p" "$t" "$c"
  done
  printf 'total\t%s\tall cpus, not idle\n' "$(awk '/^cpu /{print $2+$3+$4+$7+$8}' /proc/stat)"
  printf 'idle\t%s\tall cpus, idle\n' "$(awk '/^cpu /{print $5+$6}' /proc/stat)"
}
snap > "$OUT/before.tsv"; date +%s.%N > "$OUT/start"
ros2 bag play "$DATA/recordings/bags/sample-rosbag" -r "$RATE" > "$OUT/bag.log" 2>&1
date +%s.%N > "$OUT/end"; snap > "$OUT/after.tsv"
printf '{"monitor":%s,"probe":%s,"rate":%s}\n' "$MONITOR" "$PROBE" "$RATE" > "$OUT/meta.json"
kill -INT -- "-$LAUNCH" 2>/dev/null
for _ in $(seq 20); do kill -0 "$LAUNCH" 2>/dev/null || break; sleep 1; done
kill -KILL -- "-$LAUNCH" 2>/dev/null; wait "$LAUNCH" 2>/dev/null
exit 0
