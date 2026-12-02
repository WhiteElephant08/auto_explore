# ROS1 Noetic (Ubuntu 20.04) + everything auto_explore needs, for hosts that
# cannot install Noetic natively (Ubuntu 22.04 and newer).
# ros:noetic-ros-base is multi-arch (amd64 / arm64 / armv7) and already points
# apt at the final Noetic snapshot (snapshots.ros.org/noetic/final).
FROM ros:noetic-ros-base

# faster Ubuntu mirror, e.g. --build-arg UBUNTU_MIRROR=mirrors.tuna.tsinghua.edu.cn
ARG UBUNTU_MIRROR=
# WITH_SIM=0 skips Gazebo + TurtleBot3 (smaller image for the robot computer)
ARG WITH_SIM=1

# (amd64 sources use .../ubuntu/, arm64 already use .../ubuntu-ports/; both kept)
RUN if [ -n "$UBUNTU_MIRROR" ]; then \
      sed -i -E "s#https?://(archive|security|ports)\.ubuntu\.com#http://$UBUNTU_MIRROR#g" /etc/apt/sources.list; \
    fi

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-noetic-desktop \
      ros-noetic-slam-toolbox \
      ros-noetic-move-base \
      ros-noetic-global-planner \
      ros-noetic-dwa-local-planner \
      ros-noetic-map-server \
      ros-noetic-explore-lite \
      ros-noetic-rplidar-ros \
      ros-noetic-teleop-twist-keyboard \
      python3-scipy python3-matplotlib python3-pytest python3-nose \
      python-is-python3 ffmpeg nano less usbutils \
    && if [ "$WITH_SIM" = "1" ]; then \
         apt-get install -y --no-install-recommends \
           ros-noetic-turtlebot3 ros-noetic-turtlebot3-simulations; \
       fi \
    && rm -rf /var/lib/apt/lists/*

RUN echo 'source /opt/ros/noetic/setup.bash' >> /root/.bashrc && \
    echo '[ -f /root/explore_ws/devel/setup.bash ] && source /root/explore_ws/devel/setup.bash' >> /root/.bashrc && \
    echo 'export TURTLEBOT3_MODEL=${TURTLEBOT3_MODEL:-burger}' >> /root/.bashrc

WORKDIR /root/explore_ws
CMD ["bash"]
