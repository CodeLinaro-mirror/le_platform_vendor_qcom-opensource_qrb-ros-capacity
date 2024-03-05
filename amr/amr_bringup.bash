source /opt/ros/foxy/setup.bash
source install/setup.bash
ros2 launch navigator qti_navigator_bringup.launch.py &
sleep 2
ros2 launch amr_controller qti_amr_controller_bringup.launch.py &
sleep 2
ros2 launch amr_daemon qti_amr_daemon_bringup.launch.py &
sleep 2
LD_LIBRARY_PATH=$LD_LIBRARY_PATH:/home/xiaowz/xiaowz/amr_ws/test_app/out
export LD_LIBRARY_PATH
./test_app/out/test_app
