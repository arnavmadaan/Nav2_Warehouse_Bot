# AMR-0 in a container: builds the workspace and can run a full mission headless.
#
#   docker build -f docker/Dockerfile -t amr0 .
#   docker run --rm amr0                                   # run one mission headless, then exit
#   docker run --rm amr0 colcon test-result --verbose       # see test results from the build
#
# No GPU is needed: Gazebo renders the laser in software (Mesa llvmpipe), so it runs
# slower than real time on small machines, but the results are the same.
FROM ros:jazzy-ros-base

SHELL ["/bin/bash", "-c"]
ENV DEBIAN_FRONTEND=noninteractive \
    GZ_IP=127.0.0.1 \
    ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

WORKDIR /ws
# Dependencies first, so editing code doesn't re-download them.
COPY src/amr_description/package.xml src/amr_description/
COPY src/amr_gazebo/package.xml      src/amr_gazebo/
COPY src/amr_navigation/package.xml  src/amr_navigation/
COPY src/amr_mission/package.xml     src/amr_mission/
COPY src/amr_costmap_plugins/package.xml src/amr_costmap_plugins/
COPY src/amr_bt_nodes/package.xml   src/amr_bt_nodes/
RUN apt-get update \
 && rosdep update --rosdistro jazzy \
 && rosdep install --from-paths src --ignore-src -y --rosdistro jazzy \
 && apt-get install -y --no-install-recommends libegl1 libgl1-mesa-dri python3-pytest \
 && rm -rf /var/lib/apt/lists/*

COPY src/ src/
COPY tools/ tools/
RUN source /opt/ros/jazzy/setup.bash \
 && colcon build --event-handlers console_cohesion+ \
 && colcon test --event-handlers console_direct+ \
 && colcon test-result --verbose

COPY docker/entrypoint.sh /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["ros2", "launch", "amr_mission", "mission.launch.py", "mission:=restock_A", "gui:=false", "rviz:=false", "stop_when_done:=true", "csv:=/ws/mission_log.csv"]
