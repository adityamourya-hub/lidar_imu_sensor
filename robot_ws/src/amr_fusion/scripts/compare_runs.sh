#!/usr/bin/env bash
# Score several runs side by side, e.g. baseline vs slip vs tuned replays.
#   ./scripts/compare_runs.sh ~/fusion_runs/baseline ~/fusion_runs/slip_01 ~/fusion_runs/slip_01_try2
set -euo pipefail
if [ "$#" -lt 1 ]; then
  echo "usage: $0 <bag_dir> [<bag_dir> ...]" >&2
  exit 1
fi
for bag in "$@"; do
  echo "================ $(basename "$bag") ================"
  ros2 run amr_fusion evaluate_bag "$bag"
done
