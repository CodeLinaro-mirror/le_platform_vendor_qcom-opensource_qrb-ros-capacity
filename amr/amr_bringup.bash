source /opt/ros/foxy/setup.bash
source install/setup.bash

ros2 launch navigator qti_navigator_bringup.launch.py &
sleep 2
ros2 launch amr_controller qti_amr_controller_bringup.launch.py &
