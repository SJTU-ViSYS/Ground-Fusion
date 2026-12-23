#!/bin/bash
# Play the authors' bags through vins_node with the released configs and compare the ATE with the paper.
#
# Environment (defaults in brackets):
#   DATA     folder filled by fetch_data.sh [/data]
#   OUT      result folder [a new temporary folder]
#   SEQS     sequences ["office3 motionblur3 anomaly static1_head"]
#   RUNS     runs per sequence and variant [3]
#   RATE     playback rate [0.5]
#   VARIANTS "released" is the unchanged config, others are "name:key=value,key=value"
#            ["released"; anomaly also runs "no_detect:wdetect=0", the paper's baseline of Table IV]
set -eo pipefail
DATA=${DATA:-/data}
OUT=${OUT:-$(mktemp -d)}
SEQS=${SEQS:-office3 motionblur3 anomaly static1_head}
RUNS=${RUNS:-3}
RATE=${RATE:-0.5}
WS=/catkin_ws
SRC=$WS/src/Ground-Fusion
HERE=$SRC/docker
source $WS/devel/setup.bash
mkdir -p "$OUT"
RESULTS=$OUT/results.txt
: > "$RESULTS"
echo "[demo] results in $OUT, rate $RATE, $RUNS runs"

export ROS_HOME=$OUT/ros ROS_LOG_DIR=$OUT/ros/log MPLCONFIGDIR=$OUT/ros
roscore > "$OUT/roscore.log" 2>&1 &
CORE=$!
Xvfb :49 -screen 0 1280x1024x24 -nolisten tcp > "$OUT/xvfb.log" 2>&1 &
XVFB=$!
export DISPLAY=:49
trap 'kill $CORE $XVFB 2>/dev/null || true' EXIT
for _ in $(seq 60); do rostopic list > /dev/null 2>&1 && break; sleep 0.5; done
rostopic list > /dev/null || { echo "[demo] roscore did not start, see $OUT/roscore.log"; exit 1; }

run_one() { # sequence variant overrides(comma separated) run
  local seq=$1 name=$2 run=$4 dir=$OUT/$1/$2/run$4 config=groundchallenge.yaml node first=0
  [ "$seq" = anomaly ] && config=m2dgrp.yaml
  [ "$seq" = static1_head ] && first=10
  mkdir -p "$dir"
  # shellcheck disable=SC2086
  python3 $HERE/make_config.py $SRC/config/realsense/$config "$dir/config.yaml" "$dir" ${3//,/ }
  stdbuf -oL $WS/devel/lib/vins/vins_node "$dir/config.yaml" > "$dir/node.log" 2>&1 &
  node=$!
  sleep 3
  rosbag play --quiet -d 2 -r "$RATE" "$BAG" --topics /camera/color/image_raw \
    /camera/aligned_depth_to_color/image_raw /camera/imu /odom > "$dir/play.log" 2>&1 || true
  sleep 4
  if kill -0 $node 2>/dev/null; then alive=1; else alive=0; fi
  # on SIGINT the node aborts in the destructor of a running thread; vio.txt is already complete
  kill -INT $node 2>/dev/null || true
  for _ in $(seq 20); do kill -0 $node 2>/dev/null || break; sleep 0.25; done
  kill -KILL $node 2>/dev/null || true
  { wait $node || true; } 2>/dev/null
  python3 $HERE/evaluate.py "$DATA/${seq}_gt.txt" "$dir/vio.txt" "$OUT/$seq/info.npz" \
    --label "$seq $name run$run alive=$alive" | tee -a "$RESULTS"
  python3 $HERE/evaluate.py "$DATA/${seq}_gt.txt" "$dir/vio.txt" "$OUT/$seq/info.npz" --first 10 \
    --label "$seq $name run$run first10s" | tee -a "$RESULTS"
  echo "[node] $seq $name run$run init: $(grep -aoE '(Stationary|Wheel activation|Visual[a-z ]*|Initialization)[a-z ]* (successful|finish)[!a-z]*' "$dir/node.log" | head -1)" \
    "| anomaly frames: $(grep -ac 'wheel anomaly, skip' "$dir/node.log" || true)" \
    "| unmatched images: $(grep -ac 'throw img' "$dir/node.log" || true)" \
    "| failures: $(grep -aciE 'failure detection|system reboot' "$dir/node.log" || true)" | tee -a "$RESULTS"
}

for seq in $SEQS; do
  BAG=$DATA/$seq.bag
  mkdir -p "$OUT/$seq"
  python3 $HERE/bag_info.py "$BAG" "$OUT/$seq/info.npz"
  for kind in odom imuodom; do
    python3 $HERE/evaluate.py "$DATA/${seq}_gt.txt" none "$OUT/$seq/info.npz" --kind $kind \
      --label "$seq $kind" | tee -a "$RESULTS"
  done
  variants=${VARIANTS:-released}
  [ -z "${VARIANTS:-}" ] && [ "$seq" = anomaly ] && variants="released no_detect:wdetect=0"
  for variant in $variants; do
    name=${variant%%:*}
    overrides=${variant#*:}
    [ "$name" = "$variant" ] && overrides=
    for run in $(seq "$RUNS"); do run_one "$seq" "$name" "$overrides" "$run"; done
  done
done
python3 $HERE/verdict.py "$RESULTS"
