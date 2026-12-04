# ROS 2 Jazzy digital-twin image: Dobot CR5AF + Realman ECO63 in Gazebo Harmonic,
# driven through MoveIt 2 and arm_api2.
#
# Runs as root, workspace in /root/arms_ws (same convention as the other arm_api2 images).
# Pinned commits:
#   arm_api2 + arm_api2_msgs  feat/review-fixes (latest apirsic commit)
#   DOBOT_6Axis_ROS2_V4       jazzy  (cra_description, cr5_moveit, dobot_gazebo, dobot_bringup_v4 driver)
#   ros2_rm_robot             jazzy  (rm_description, rm_eco63_config, rm_gazebo, rm_driver)
# If /workspace/ws/install exists (mounted), it is sourced on top (see ros_env.sh).
FROM ros:jazzy-ros-base

# Pinned refs. To update, change the SHA (and branch, if it moved) and rebuild.
ARG ARM_API2_BRANCH=feat/review-fixes
ARG ARM_API2_REF=d4d751387cc570428035fb0be71b7c9f00e92778
ARG ARM_API2_MSGS_BRANCH=feat/review-fixes
ARG ARM_API2_MSGS_REF=d2b15621662a5fde6181eb1c39f149f9ba4aa4d0
ARG DOBOT_BRANCH=jazzy
ARG DOBOT_REF=89d47c66a6e0c654dbbe6819f2291132ad0ce979
ARG REALMAN_BRANCH=jazzy
ARG REALMAN_REF=f37a6652f9fd6aecc1c484b9263e56f821c98067

ENV DEBIAN_FRONTEND=noninteractive \
    ROS_DISTRO=jazzy \
    LANG=C.UTF-8 \
    LC_ALL=C.UTF-8 \
    RCUTILS_CONSOLE_OUTPUT_FORMAT="[{severity}] [{time}] [{name}]: {message}"

# --- apt over HTTPS ---------------------------------------------------------
# Some networks intercept plain HTTP (port 80) and answer every apt request with 404.
# Ubuntu mirrors serve the same paths over HTTPS; packages.ros.org's certificate does
# not match its name, so use the OSU OSL mirror (same content, valid cert) instead.
# Idempotent; re-run before every apt-get update in case a package rewrites the sources.
RUN printf '#!/bin/sh\nsed -i -e "s|http://archive.ubuntu.com|https://archive.ubuntu.com|g" -e "s|http://security.ubuntu.com|https://security.ubuntu.com|g" -e "s|http://packages.ros.org/|https://ftp.osuosl.org/pub/ros/packages.ros.org/|g" /etc/apt/sources.list.d/*\n' \
        > /usr/local/bin/apt-https && chmod +x /usr/local/bin/apt-https && apt-https

# --- System + ROS packages -------------------------------------------------
# Gazebo Harmonic comes in through ros-jazzy-ros-gz (gz_*_vendor packages), so no
# separate OSRF apt repo is needed. rosdep below fills in whatever the repos add.
RUN apt-get update && apt-get install -y --no-install-recommends \
        sudo git curl wget less nano vim tmux htop \
        openssh-client bash-completion python3-pip python3-colcon-common-extensions \
        # OpenGL/EGL for Gazebo (ogre2) and RViz; the NVIDIA driver libs come from the toolkit
        libgl1 libegl1 libglu1-mesa mesa-utils \
        # simulation
        ros-jazzy-ros-gz ros-jazzy-gz-ros2-control \
        ros-jazzy-ros2-control ros-jazzy-ros2-controllers \
        # MoveIt 2 (+ what arm_api2 links against)
        ros-jazzy-moveit ros-jazzy-moveit-servo ros-jazzy-moveit-visual-tools \
        ros-jazzy-moveit-planners-chomp ros-jazzy-pilz-industrial-motion-planner \
        # description / visualization
        ros-jazzy-xacro ros-jazzy-robot-state-publisher \
        ros-jazzy-joint-state-publisher ros-jazzy-joint-state-publisher-gui \
        ros-jazzy-rviz2 ros-jazzy-rqt-graph ros-jazzy-rqt-joint-trajectory-controller \
        ros-jazzy-rqt-service-caller ros-jazzy-rqt-reconfigure \
        # DDS used by the other arm_api2 images
        ros-jazzy-rmw-cyclonedds-cpp \
        # recording + UI bridge (same stack as data_collection)
        ros-jazzy-rosbag2 ros-jazzy-rosbag2-storage-mcap ros-jazzy-foxglove-bridge \
    && rm -rf /var/lib/apt/lists/*

# --- Workspace: arm_api2 + vendor packages at pinned commits ---------------
WORKDIR /root/arms_ws/src
RUN clone() { git clone -q -b "$2" "$1" "$3" && git -C "$3" checkout -q "$4"; } \
    && clone https://github.com/CroboticSolutions/arm_api2.git      "${ARM_API2_BRANCH}"      arm_api2      "${ARM_API2_REF}" \
    && clone https://github.com/CroboticSolutions/arm_api2_msgs.git "${ARM_API2_MSGS_BRANCH}" arm_api2_msgs "${ARM_API2_MSGS_REF}" \
    && clone https://github.com/Dobot-Arm/DOBOT_6Axis_ROS2_V4.git   "${DOBOT_BRANCH}"         DOBOT_6Axis_ROS2_V4 "${DOBOT_REF}" \
    && clone https://github.com/RealManRobot/ros2_rm_robot.git      "${REALMAN_BRANCH}"       ros2_rm_robot "${REALMAN_REF}"

WORKDIR /root/arms_ws
RUN apt-https && apt-get update \
    && rosdep update --rosdistro ${ROS_DISTRO} \
    && rosdep install --from-paths src --ignore-src -r -y --rosdistro ${ROS_DISTRO} \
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
