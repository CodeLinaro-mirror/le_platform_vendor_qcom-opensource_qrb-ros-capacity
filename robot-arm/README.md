# QTI ARM  Service

## Packages

| Name                            | Descriptions                                                                      |
| ------------------------------- | --------------------------------------------------------------------------------- |
| qti_arm_manager                 | The C/C++ library for arm manager. it provides ARM HAL interface.                 |
| qti_arm_interfaces              | ROS 2 ARM control interfaces definition.                                          |
| qti_arm_daemon                  | ROS 2 realized ARM service.                                                       |
| arm_ros2_test                   | Keyboard command line tools to control ARM robot with ROS 2 service.              |

## Build and Run

Run robot arm

```bash

cd qti_arm
source /opt/ros/foxy/setup.bash

colcon build
source install/setup.bash

ros2 launch qti_arm_daemon qti_arm_daemon.launch.py
```

Run keyboard test tool

```bash
cd qti_amr_robot_control
source install/setup.bash

ros2 run arm_ros2_test base_control

```

Use keyboard to control
```
---------------------------------------------------------------
1 : get arm state
2 : get arm tcp pose
3 : enable teach mode
4 : disable teach mode
5 : check arm target reachable (target:(0,0,0,0,0,0))
6 : move arm joint (target:(0,0,0,0,0,0))

CTRL-C to quit
```