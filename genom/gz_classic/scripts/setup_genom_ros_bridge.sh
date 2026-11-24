

# Clone genom_ros_ctl
echo "Cloning genom_ros_ctl..."
cd /root/catkin_ws/src
git clone git@github.com:CroboticSolutions/genom_ros_ctl.git
git -C genom_ros_ctl checkout NDT_1.0

# Clone genom_ros_bridge
echo "Cloning genom_ros_bridge..."
cd /root/catkin_ws/src
git clone git@github.com:CroboticSolutions/ros_gui_bridge.git
git -C ros_gui_bridge checkout NDT_1.0

# Clone rospy_message_converter
echo "Cloning rospy_message_converter..."
cd /root/catkin_ws/src
git clone git@github.com:DFKI-NI/rospy_message_converter.git

echo "Building catkin_ws..."
cd /root/catkin_ws
catkin_make -DCATKIN_ENABLE_TESTING=OFF -DCMAKE_BUILD_TYPE=Release