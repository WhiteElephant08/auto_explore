#!/usr/bin/env bash
# Install dependencies and build auto_explore on Ubuntu 20.04 (Noetic) or
# 18.04 (Melodic). Run from the workspace root:  bash setup_ubuntu.sh
set -e

if [ "$(lsb_release -cs 2>/dev/null)" = "jammy" ] || [ "$(lsb_release -cs 2>/dev/null)" = "noble" ]; then
  echo "This is Ubuntu $(lsb_release -rs): ROS1 Noetic has no packages for it."
  echo "Use the Docker route instead: bash docker/build.sh && bash docker/run.sh (see 交接文档.md)"
  exit 1
fi

if [ -z "$ROS_DISTRO" ]; then
  for d in noetic melodic; do
    if [ -f /opt/ros/$d/setup.bash ]; then source /opt/ros/$d/setup.bash; break; fi
  done
fi
if [ -z "$ROS_DISTRO" ]; then
  echo "ROS1 not found in /opt/ros (need noetic or melodic)"; exit 1
fi
echo "ROS_DISTRO=$ROS_DISTRO"

if [ "$ROS_DISTRO" = "noetic" ]; then PY=python3; else PY=python; fi

sudo apt-get update
sudo apt-get install -y \
  ros-$ROS_DISTRO-slam-toolbox \
  ros-$ROS_DISTRO-move-base \
  ros-$ROS_DISTRO-global-planner \
  ros-$ROS_DISTRO-dwa-local-planner \
  ros-$ROS_DISTRO-map-server \
  ros-$ROS_DISTRO-tf2-ros \
  ros-$ROS_DISTRO-rviz \
  $PY-numpy $PY-scipy $PY-matplotlib $PY-pytest $PY-nose   ros-$ROS_DISTRO-explore-lite ros-$ROS_DISTRO-teleop-twist-keyboard

# optional: Gazebo test with TurtleBot3 (skip with NO_SIM=1)
if [ -z "$NO_SIM" ]; then
  sudo apt-get install -y ros-$ROS_DISTRO-turtlebot3 \
    ros-$ROS_DISTRO-turtlebot3-simulations || \
    echo "turtlebot3 packages not installed; sim_turtlebot3.launch unavailable"
fi

cd "$(dirname "$0")"
chmod +x src/auto_explore/scripts/*.py   # lost when copied from Windows
catkin_make -DCMAKE_BUILD_TYPE=Release
echo
echo "Build done. Add to ~/.bashrc:"
echo "  source $(pwd)/devel/setup.bash"
echo "Unit tests:   $PY -m pytest src/auto_explore/test   (or catkin_make run_tests)"
echo "Gazebo demo:  export TURTLEBOT3_MODEL=burger; roslaunch auto_explore sim_turtlebot3.launch autostart:=true"
