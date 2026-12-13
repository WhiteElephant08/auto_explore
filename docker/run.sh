#!/usr/bin/env bash
# Start the Noetic container, or open another shell in it if it is running.
#   bash docker/run.sh                 first terminal (keep it open)
#   bash docker/run.sh                 every further terminal
# Optional env: GPU=1 (needs nvidia-container-toolkit), ROS_MASTER_URI, ROS_IP,
#               TURTLEBOT3_MODEL (default burger)
WS="$(cd "$(dirname "$0")/.." && pwd)"
NAME=auto_explore

if docker ps --format '{{.Names}}' | grep -qx "$NAME"; then
  exec docker exec -it "$NAME" bash
fi

mkdir -p "$HOME/explore_logs" "$HOME/.gazebo/models"
xhost +local:root >/dev/null 2>&1 || echo "xhost not available: RViz/Gazebo windows may not open"

GPU_ARGS=""
if [ "${GPU:-0}" = "1" ]; then
  GPU_ARGS="--gpus all -e NVIDIA_DRIVER_CAPABILITIES=all"
fi

# --net=host: ROS topics are shared with the host and other machines
# --privileged -v /dev:/dev: lidar / chassis USB-serial devices
exec docker run -it --rm --name "$NAME" \
  --net=host --ipc=host --privileged \
  -e DISPLAY="$DISPLAY" -e QT_X11_NO_MITSHM=1 \
  -e DISABLE_ROS1_EOL_WARNINGS=1 \
  -e GAZEBO_MODEL_DATABASE_URI="" \
  -e TURTLEBOT3_MODEL="${TURTLEBOT3_MODEL:-burger}" \
  ${ROS_MASTER_URI:+-e ROS_MASTER_URI=$ROS_MASTER_URI} \
  ${ROS_IP:+-e ROS_IP=$ROS_IP} \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v /dev:/dev \
  -v "$WS":/root/explore_ws \
  -v "$HOME/explore_logs":/root/explore_logs \
  -v "$HOME/.gazebo/models":/root/.gazebo/models \
  $GPU_ARGS \
  auto_explore:noetic bash
