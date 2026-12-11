#!/usr/bin/env bash
# Project 2 terminal layout (tmux). RViz2/PlotJuggler/rqt_plot open as their own windows.
#   window "sim"   : Gazebo + slip injector + rf2o + EKF + drive pattern
#   window "watch" : EKF output | diagnostics (rejected measurements) | slip flag
#   window "plots" : PlotJuggler (live) and rqt_plot of wheel vs fused vs ground-truth x
set -e
WS="$(cd "$(dirname "$0")/../robot_ws" && pwd)"
S=amr_fusion
SRC="source /opt/ros/jazzy/setup.bash && source $WS/install/setup.bash"
tmux has-session -t $S 2>/dev/null && exec tmux attach -t $S

tmux new-session -d -s $S -n sim
tmux send-keys -t $S:sim "$SRC && ros2 launch amr_fusion fusion.launch.py slip:=true" C-m

tmux new-window -t $S -n watch
tmux send-keys -t $S:watch "$SRC && sleep 15 && ros2 topic echo /odometry/filtered --field pose.pose.position" C-m
tmux split-window -h -t $S:watch
tmux send-keys -t $S:watch.1 "$SRC && sleep 15 && ros2 topic echo /diagnostics | grep -A3 -i ekf" C-m
tmux split-window -v -t $S:watch.1
tmux send-keys -t $S:watch.2 "$SRC && sleep 15 && ros2 topic echo /wheel/slip_active --field data" C-m

tmux new-window -t $S -n plots
tmux send-keys -t $S:plots "$SRC && sleep 15 && ros2 run plotjuggler plotjuggler &" C-m
tmux send-keys -t $S:plots "$SRC && sleep 2 && ros2 run rqt_plot rqt_plot /wheel/odom/pose/pose/position/x /odometry/filtered/pose/pose/position/x /ground_truth/odom/pose/pose/position/x" C-m
tmux select-window -t $S:sim
exec tmux attach -t $S
