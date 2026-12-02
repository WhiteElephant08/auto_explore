#!/usr/bin/env bash
# Build the auto_explore:noetic image.
#   bash docker/build.sh
#   UBUNTU_MIRROR=mirrors.tuna.tsinghua.edu.cn bash docker/build.sh   # faster apt in China
#   WITH_SIM=0 bash docker/build.sh                                   # no Gazebo (robot computer)
set -e
cd "$(dirname "$0")"
docker build -t auto_explore:noetic \
  ${UBUNTU_MIRROR:+--build-arg UBUNTU_MIRROR=$UBUNTU_MIRROR} \
  ${WITH_SIM:+--build-arg WITH_SIM=$WITH_SIM} .
echo "image auto_explore:noetic ready; start it with: bash docker/run.sh"
