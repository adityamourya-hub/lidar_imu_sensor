#!/usr/bin/env bash
# The whole experiment: baseline run, slip run, score both. Each run ends when the drive
# pattern finishes (~110 s sim time); stop with Ctrl-C if you want it shorter.
set -e
WS="$(cd "$(dirname "$0")/../robot_ws" && pwd)"
source /opt/ros/jazzy/setup.bash && source $WS/install/setup.bash
RUNS=~/fusion_runs; mkdir -p $RUNS
for run in baseline:false slip_01:true; do
  name=${run%%:*}; slip=${run##*:}
  echo "=== run $name (slip=$slip)"
  timeout 150 ros2 launch amr_fusion fusion.launch.py slip:=$slip record:=true run_name:=$name headless:=true || true
done
for name in baseline slip_01; do
  echo "=== score $name"; ros2 run amr_fusion evaluate_bag $RUNS/$name
done
echo "plots: $RUNS/*/eval_plot.png"
