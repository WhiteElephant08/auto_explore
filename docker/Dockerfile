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
      python-is-python3 ffmpeg git nano less usbutils \
    && if [ "$WITH_SIM" = "1" ]; then \
         apt-get install -y --no-install-recommends \
           ros-noetic-turtlebot3 ros-noetic-turtlebot3-simulations \
           ros-noetic-gazebo-plugins \
         && sed -i 's|<max_angle>6.28319</max_angle>|<max_angle>6.28318</max_angle>|g' \
              /opt/ros/noetic/share/turtlebot3_description/urdf/turtlebot3_*.gazebo.xacro; \
       fi \
    && rm -rf /var/lib/apt/lists/*

# Prefetch the 4 external Gazebo models referenced by turtlebot3_house so Gazebo
# does not hang trying to download them at runtime (best-effort if offline).
RUN if [ "$WITH_SIM" = "1" ]; then \
      (git clone --depth 1 --filter=blob:none --no-checkout \
         https://github.com/osrf/gazebo_models.git /tmp/gazebo_models \
       && cd /tmp/gazebo_models \
       && git sparse-checkout init --cone \
       && git sparse-checkout set cafe_table first_2015_trash_can mailbox table_marble \
       && git checkout \
       && cp -r cafe_table first_2015_trash_can mailbox table_marble /usr/share/gazebo-11/models/ \
       && rm -rf /tmp/gazebo_models) \
      || echo "Warning: failed to prefetch Gazebo models; place them in ~/.gazebo/models if world:=house hangs"; \
    fi

RUN echo 'source /opt/ros/noetic/setup.bash' >> /root/.bashrc && \
    echo '[ -f /root/explore_ws/devel/setup.bash ] && source /root/explore_ws/devel/setup.bash' >> /root/.bashrc && \
    echo 'export TURTLEBOT3_MODEL=${TURTLEBOT3_MODEL:-burger}' >> /root/.bashrc

WORKDIR /root/explore_ws
CMD ["bash"]
