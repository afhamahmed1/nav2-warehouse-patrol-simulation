FROM ros:jazzy-ros-base

# Simulator, navigation stack and robot model
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-navigation2 \
      ros-jazzy-nav2-bringup \
      ros-jazzy-nav2-minimal-tb3-sim \
      ros-jazzy-nav2-simple-commander \
      ros-jazzy-ros-gz \
      ros-jazzy-rviz2 \
      python3-pytest \
      python3-yaml \
    && rm -rf /var/lib/apt/lists/*

# A small desktop you can open in a web browser, so the simulator window works
# the same way on Windows, Mac and Linux
RUN apt-get update && apt-get install -y --no-install-recommends \
      novnc openbox websockify x11vnc xvfb \
    && rm -rf /var/lib/apt/lists/*

# Keep the robot's messages inside this container, away from other ROS machines
ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_IP=127.0.0.1

WORKDIR /ws
COPY warehouse_patrol src/warehouse_patrol
RUN . /opt/ros/jazzy/setup.sh && colcon build --symlink-install

COPY docker/entrypoint.sh docker/openbox.xml /
ENTRYPOINT ["bash", "/entrypoint.sh"]
