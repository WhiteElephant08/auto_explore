#!/usr/bin/env bash
# Open a 4-window tmux session over SSH for real-robot bringup, SLAM/nav,
# exploration control, and live diagnostics without auto-moving the robot.
#
# Usage:
#   bash tools/real_robot_tmux.sh
#   USE_DOCKER=1 MAX_LASER_RANGE=8.0 bash tools/real_robot_tmux.sh
set -euo pipefail

SESSION="${SESSION:-auto_explore}"
WS_DIR="$(cd "$(dirname "$0")/.." && pwd)"
USE_DOCKER="${USE_DOCKER:-0}"
MAX_LASER_RANGE="${MAX_LASER_RANGE:-8.0}"
OBSTACLE_RANGE="${OBSTACLE_RANGE:-3.0}"
RAYTRACE_RANGE="${RAYTRACE_RANGE:-3.5}"
GAIN_RADIUS="${GAIN_RADIUS:-2.5}"
STRATEGY="${STRATEGY:-tour}"
BASE_FRAME="${BASE_FRAME:-base_footprint}"
TIME_LIMIT="${TIME_LIMIT:-300}"

if ! command -v tmux >/dev/null 2>&1; then
  echo "tmux is not installed. Run: sudo apt install -y tmux"
  exit 1
fi

if tmux has-session -t "$SESSION" 2>/dev/null; then
  exec tmux attach-session -t "$SESSION"
fi

if [ "$USE_DOCKER" = "1" ]; then
  SHELL_SETUP="cd \"$WS_DIR\" && bash docker/run.sh"
else
  SHELL_SETUP="cd \"$WS_DIR\" && [ -f devel/setup.bash ] && source devel/setup.bash"
fi

tmux new-session -d -s "$SESSION" -n bringup
tmux send-keys -t "$SESSION:bringup" "$SHELL_SETUP" C-m
tmux send-keys -t "$SESSION:bringup" "# Step 1: start chassis driver + lidar (adjust lidar_port / laser_pose):" C-m
tmux send-keys -t "$SESSION:bringup" "# roslaunch auto_explore robot_bringup_template.launch lidar_port:=/dev/ttyUSB0 laser_pose:='0.10 0 0.18 0 0 0'" C-m

tmux new-window -t "$SESSION" -n slam_nav
tmux send-keys -t "$SESSION:slam_nav" "$SHELL_SETUP" C-m
tmux send-keys -t "$SESSION:slam_nav" "# Step 2: start SLAM + move_base + explore_server + coverage_logger (headless):" C-m
tmux send-keys -t "$SESSION:slam_nav" "# roslaunch auto_explore explore_slam.launch rviz:=false base_frame:=$BASE_FRAME strategy:=$STRATEGY max_laser_range:=$MAX_LASER_RANGE obstacle_range:=$OBSTACLE_RANGE raytrace_range:=$RAYTRACE_RANGE gain_radius:=$GAIN_RADIUS" C-m

tmux new-window -t "$SESSION" -n control
tmux send-keys -t "$SESSION:control" "$SHELL_SETUP" C-m
tmux send-keys -t "$SESSION:control" "# Step 3a (check): rosrun auto_explore check_setup.py" C-m
tmux send-keys -t "$SESSION:control" "# Step 3b (run):   rosrun auto_explore start_explore.py _time_limit:=$TIME_LIMIT _return_home:=true _save_map_prefix:=~/explore_logs/final" C-m
tmux send-keys -t "$SESSION:control" "# Step 3c (STOP):  rostopic pub -1 /explore_server/explore/cancel actionlib_msgs/GoalID '{}' && rostopic pub -1 /cmd_vel geometry_msgs/Twist '{}'" C-m

tmux new-window -t "$SESSION" -n monitor
tmux send-keys -t "$SESSION:monitor" "$SHELL_SETUP" C-m
tmux send-keys -t "$SESSION:monitor" "# Diagnostics: rostopic hz /scan  |  rosrun tf tf_echo map $BASE_FRAME  |  ls -lh ~/explore_logs" C-m

tmux select-window -t "$SESSION:bringup"
exec tmux attach-session -t "$SESSION"
