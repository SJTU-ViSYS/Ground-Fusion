#!/bin/bash
# Download the authors' public rosbags (no account needed) and ground truth into a folder.
# Usage: fetch_data.sh <data dir> [sequence ...]     (default: office3 motionblur3 anomaly static1_head)
# The 1drv.ms links in the dataset READMEs answer 403 to curl; these are the authors' earlier SharePoint
# links, taken from the git history of the same READMEs. static1_head is only the first 600 MB of static1
# (about 20 s), enough for the initialisation test (Table II uses the first 10 s).
set -euo pipefail
DIR=${1:?usage: fetch_data.sh <data dir> [sequence ...]}
shift
SEQS=("$@")
[ ${#SEQS[@]} -gt 0 ] || SEQS=(office3 motionblur3 anomaly static1_head)
SP=https://sjtueducn-my.sharepoint.com/:u:/g/personal/594666_sjtu_edu_cn
GC=https://raw.githubusercontent.com/sjtuyinjie/Ground-Challenge/main/psudo_gt
MP=https://raw.githubusercontent.com/SJTU-ViSYS/M2DGR-plus/main/gt
mkdir -p "$DIR"

fetch() { # name link size limit
  local out="$DIR/$1.bag" jar try have
  jar=$(mktemp)
  for try in $(seq 1 30); do
    have=$(stat -c %s "$out" 2>/dev/null || echo 0)
    [ "$have" -ge "$3" ] && break
    echo "[fetch] $1: try $try, have $have of $3 bytes"
    curl -fsSL -c "$jar" -b "$jar" --connect-timeout 30 --speed-limit 20000 --speed-time 60 \
      -r "$have-$(($3 - 1))" "$SP/$2&download=1" >> "$out" || sleep 10
  done
  rm -f "$jar"
  have=$(stat -c %s "$out")
  [ "$have" -eq "$3" ] || { echo "[fetch] $1: incomplete ($have of $3)"; exit 1; }
  echo "[fetch] $1: complete, $have bytes"
}

for s in "${SEQS[@]}"; do
  case $s in
    office3) fetch office3 "EVcZ-4q2s_RPqcpIX2LM70EBvUlGw9O8eiHzDjIadLko6A?e=NIf9jb" 1542263324
      curl -fsSL -o "$DIR/office3_gt.txt" $GC/office3.txt ;;
    motionblur3) fetch motionblur3 "EWMqyAlMP8hHmHTab36MkLIB3C_0X6N0n7ARrdSoPBvm1g?e=MBMXbJ" 1167858460
      curl -fsSL -o "$DIR/motionblur3_gt.txt" $GC/motionblur3.txt ;;
    anomaly) fetch anomaly "Ef8corMuVwhJsWSpp-FXkREBrTduGBO8nifC9VEb5twHVg?e=CyEeMy" 1507366415
      curl -fsSL -o "$DIR/anomaly_gt.txt" $MP/anomaly.txt ;;
    static1_head) [ -s "$DIR/static1_head.bag" ] && continue
      fetch static1_part "EbAEddIfZqhFglNNf5urVmcB9lFue_HuhJ1_bxwNnxvCGQ?e=eCSfal" 600000000
      # a cut bag has no index: rebuild it (needs rosbag, present in the demo image)
      (cd "$DIR" && rosbag reindex -q static1_part.bag && mv static1_part.bag static1_head.bag && rm -f static1_part.orig.bag)
      curl -fsSL -o "$DIR/static1_head_gt.txt" $GC/static1.txt ;;
    *) echo "unknown sequence $s"; exit 1 ;;
  esac
done
