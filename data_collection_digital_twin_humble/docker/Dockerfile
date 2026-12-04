# ROS 2 Humble digital-twin image: Dobot CR5AF + Realman ECO63 in Gazebo Fortress (Gazebo Sim 6),
# driven through MoveIt 2 and arm_api2. Humble counterpart of ../data_collection_digital_twin (Jazzy).
#
# Runs as root, workspace in /root/arms_ws (same convention as the other arm images).
# Pinned commits:
#   arm_api2             humble  (Humble MoveIt API: .h headers, old moveit_servo)
#   arm_api2_msgs        main    (no humble branch; has every msg/srv/action arm_api2 humble uses)
#   DOBOT_6Axis_ROS2_V4  CroboticSolutions fork, humble  (cra_description incl. cr5af, cr5af_moveit,
#                                                        dobot_gazebo, dobot_moveit, dobot_bringup_v4 driver)
#   ros2_rm_robot        RealManRobot, humble            (rm_description, rm_eco63_config, rm_gazebo, rm_driver)
# If /workspace/ws/install exists (mounted), it is sourced on top (see ros_env.sh).
FROM ros:humble-ros-base

# Pinned refs. To update, change the SHA (and branch, if it moved) and rebuild.
ARG ARM_API2_BRANCH=humble
ARG ARM_API2_REF=48dd53ebdc0d3f7ac9a4159dbd346a1b3023565e
ARG ARM_API2_MSGS_BRANCH=main
ARG ARM_API2_MSGS_REF=add271597d2b6b92bf4fa559e7b8fa9a65e5f8ad
ARG DOBOT_BRANCH=humble
ARG DOBOT_REF=df0815ccd21a9d1c796dc1fc277dd8c5419540e1
ARG REALMAN_BRANCH=humble
ARG REALMAN_REF=5f6c295d4f181c8428302e211e9cb53a4c3983bf

ENV DEBIAN_FRONTEND=noninteractive \
    ROS_DISTRO=humble \
    LANG=C.UTF-8 \
    LC_ALL=C.UTF-8 \
    RCUTILS_CONSOLE_OUTPUT_FORMAT="[{severity}] [{time}] [{name}]: {message}"

# --- apt over HTTPS ---------------------------------------------------------
# Some networks intercept plain HTTP (port 80) and answer every apt request with 404.
# Ubuntu mirrors serve the same paths over HTTPS; packages.ros.org's certificate does
# not match its name, so use the OSU OSL mirror (same content, valid cert) instead.
# On jammy the Ubuntu sources live in /etc/apt/sources.list, the ROS one in sources.list.d.
# Idempotent; re-run before every apt-get update in case a package rewrites the sources.
RUN printf '#!/bin/sh\nsed -i -e "s|http://archive.ubuntu.com|https://archive.ubuntu.com|g" -e "s|http://security.ubuntu.com|https://security.ubuntu.com|g" -e "s|http://packages.ros.org/|https://ftp.osuosl.org/pub/ros/packages.ros.org/|g" /etc/apt/sources.list /etc/apt/sources.list.d/*\n' \
        > /usr/local/bin/apt-https && chmod +x /usr/local/bin/apt-https && apt-https

# --- System + ROS packages -------------------------------------------------
# Gazebo Fortress comes in through ros-humble-ros-gz (the Humble default for Gazebo Sim),
# so no separate OSRF apt repo is needed. rosdep below fills in whatever the repos add.
RUN apt-get update && apt-get install -y --no-install-recommends \
        sudo git curl wget less nano vim tmux htop \
        openssh-client bash-completion python3-pip python3-colcon-common-extensions \
        # OpenGL/EGL for Gazebo (ogre2) and RViz; the NVIDIA driver libs come from the toolkit
        libgl1 libegl1 libglu1-mesa mesa-utils \
        # simulation
        ros-humble-ros-gz ros-humble-gz-ros2-control \
        ros-humble-ros2-control ros-humble-ros2-controllers \
        # MoveIt 2
        ros-humble-moveit ros-humble-moveit-servo ros-humble-moveit-visual-tools \
        ros-humble-moveit-planners-chomp ros-humble-pilz-industrial-motion-planner \
        # description / visualization
        ros-humble-xacro ros-humble-robot-state-publisher \
        ros-humble-joint-state-publisher ros-humble-joint-state-publisher-gui \
        ros-humble-rviz2 ros-humble-rqt-graph ros-humble-rqt-joint-trajectory-controller \
        ros-humble-rqt-service-caller ros-humble-rqt-reconfigure \
        # DDS used by the other arm images
        ros-humble-rmw-cyclonedds-cpp \
        # recording + UI bridge (same stack as data_collection)
        ros-humble-rosbag2 ros-humble-rosbag2-storage-mcap ros-humble-foxglove-bridge \
    && rm -rf /var/lib/apt/lists/*

# --- Workspace: arm_api2 + vendor packages at pinned commits ---------------
WORKDIR /root/arms_ws/src
RUN clone() { git clone -q -b "$2" "$1" "$3" && git -C "$3" checkout -q "$4"; } \
    && clone https://github.com/CroboticSolutions/arm_api2.git            "${ARM_API2_BRANCH}"      arm_api2            "${ARM_API2_REF}" \
    && clone https://github.com/CroboticSolutions/arm_api2_msgs.git       "${ARM_API2_MSGS_BRANCH}" arm_api2_msgs       "${ARM_API2_MSGS_REF}" \
    && clone https://github.com/CroboticSolutions/DOBOT_6Axis_ROS2_V4.git "${DOBOT_BRANCH}"   DOBOT_6Axis_ROS2_V4 "${DOBOT_REF}" \
    && clone https://github.com/RealManRobot/ros2_rm_robot.git           "${REALMAN_BRANCH}" ros2_rm_robot       "${REALMAN_REF}"

# arm_api2 humble uses yaml-cpp (YAML::LoadFile) but never finds or links it; it only linked
# when MoveIt was built from source. With the binary MoveIt the link fails, so add it here.
# Plain target_link_libraries signature, to match ament_target_dependencies. Drop this once
# the humble branch links yaml-cpp itself.
RUN printf '\n# added by docker: link yaml-cpp\nfind_package(yaml-cpp REQUIRED)\ntarget_link_libraries(moveit2_iface yaml-cpp)\n' \
        >> arm_api2/CMakeLists.txt

WORKDIR /root/arms_ws
# Skipped rosdep keys (rosdep exits 1 on any failure, even with -r):
#   warehouse_ros_mongo  rm_gazebo exec_depend, not released for Humble (MoveIt state DB, unused here)
#   message_generation   ROS 1 leftover in dobot_bringup_v4/package.xml
RUN apt-https && apt-get update \
    && apt-get install -y --no-install-recommends libyaml-cpp-dev \
    && rosdep update --rosdistro ${ROS_DISTRO} \
    && rosdep install --from-paths src --ignore-src -r -y --rosdistro ${ROS_DISTRO} \
        --skip-keys "warehouse_ros_mongo message_generation" \
    && rm -rf /var/lib/apt/lists/* \
    && . /opt/ros/${ROS_DISTRO}/setup.sh \
    && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
    && rm -rf log
# build/ is kept so a later `colcon build` in the container is incremental.

COPY docker/entrypoint.sh /entrypoint.sh
COPY docker/ros_env.sh /etc/profile.d/ros_env.sh
RUN chmod +x /entrypoint.sh \
    && echo ". /etc/profile.d/ros_env.sh" >> /root/.bashrc

WORKDIR /root/arms_ws
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
