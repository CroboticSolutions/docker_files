# Sourced by the entrypoint and by interactive shells (docker exec, VS Code terminals).
. /opt/ros/${ROS_DISTRO:-humble}/setup.bash
. /root/arms_ws/install/setup.bash
if [ -f /workspace/ws/install/setup.bash ]; then
    . /workspace/ws/install/setup.bash
fi
# Dobot launch files pick the model from DOBOT_TYPE. The CroboticSolutions fork ships cr5af.
export DOBOT_TYPE=${DOBOT_TYPE:-cr5af}
