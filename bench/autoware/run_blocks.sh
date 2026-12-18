#!/usr/bin/env bash
# Two blocks of the four conditions (monitor x probe) in this container. The order is rotated by
# the job number and reversed in the second block, so drift on one runner cancels out.
#   run_blocks.sh <out dir> <job number>
set -u
OUT="$1"; JOB="$2"; HERE=$(dirname "$(readlink -f "$0")")
CONDITIONS=("0 0" "1 0" "0 1" "1 1")
first=(); for i in 0 1 2 3; do first+=("${CONDITIONS[$(((i + JOB) % 4))]}"); done
second=(); for i in 3 2 1 0; do second+=("${first[$i]}"); done
for block in 0 1; do
  [ "$block" = 0 ] && order=("${first[@]}") || order=("${second[@]}")
  for c in "${order[@]}"; do
    read -r monitor probe <<< "$c"
    "$HERE/run_one.sh" "$OUT/b${block}_m${monitor}_p${probe}" "$monitor" "$probe" "${RATE:-0.5}" || exit 1
    echo "$(date +%T) job $JOB block $block monitor $monitor probe $probe done"
  done
done
if [ "$JOB" = 0 ]; then SIZE_PROBE=1 "$HERE/run_one.sh" "$OUT/size" 1 0 "${RATE:-0.5}"; fi
