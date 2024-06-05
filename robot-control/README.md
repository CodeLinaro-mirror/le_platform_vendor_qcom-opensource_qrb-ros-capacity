# QTI Robot base Control

## Packages

| Name                            | Descriptions                                                                      |
| ------------------------------- | --------------------------------------------------------------------------------- |
| qrb_robot_base_manager              | The C/C++ library to control robot base. it communicates with MCB using `libqrc`. |
| qrb_ros_robot_base            | ROS 2 API to control robot base, it calls `qrb_robot_base_manager`.                   |
| qrb_ros_robot_base_msgs | ROS 2 interfaces definition.                                                      |
| qrb_ros_robot_base_keyboard   | Keyboard command line tools to control Robot base with ROS 2 messages.             |
| qrb_ros_robot_base_urdf        | Robot base URDF model description and Rviz launch scripts.                         |

## Build and Run

Run robot control

```bash
apt install ros-foxy-nav2-msgs
apt install ros-foxy-xacro ros-foxy-robot-state-publisher

cd qrb_ros
source /opt/ros/foxy/setup.bash

colcon build --symlink-install
source install/setup.bash

ros2 launch qrb_ros_robot_base robot_base.launch.py
```

Run keyboard test tool

```bash
cd qrb_ros
source install/setup.bash

ros2 run qrb_ros_robot_base_keyboard robot_base
```

Use keyboard to control
```
---------------------------------------------------------------
Moving around:      Control mode:        Charger command:
   u    i    o       1   2   3   ?       8   9   0
   j    k    l      Motion mode:         Emergency command:
   m    ,    .       4   5   6   7       [   ]
---------------------------------------------------------------

k : stop

q/z : increase/decrease max speeds by 10%
w/x : increase/decrease only linear speed by 10%
e/c : increase/decrease only angular speed by 10%

1 : application control
2 : charger control
3 : remote controller
? : query current mode

4 : speed mode (for test only)
5 : driver error (for test only)
6 : motion emergency enable (for test only)
7 : motion emergency disable (for test only)

8 : start charging
9 : stop charging
0 : get battery state

[ : emergency enable
] : emergency disable

CTRL-C to quit
```

## Parameters

### Parameters Definition

| Name                   | Value Description | Default Value       |
| ---------------------- | ----------------- | ------------------- |
| car_wheel_perimeter    | float (m)         | 0.4115              |
| car_wheel_space        | float (m)         | 0.3302              |
| imu_enable             | bool              | false               |
| motion_max_speed       | float (m/s)       | 1.0                 |
| motion_max_angle_speed | float (rad/s)     | 1.5                 |
| motion_pid_speed       | float[3]          | [400.0, 200.0, 0.0] |
| motion_odom_frequency  | 1-50              | 50                  |
| motion_tf_enable       | bool              | true                |
| rc_enable              | bool              | true                |
| rc_max_speed           | float (m/s)       | 0.8                 |
| rc_max_angle_speed     | float (rad/s)     | 2.0                 |
| scale_speed            | float             | 1.0                 |
| scale_speed_odom       | float             | 1.0                 |
| ultra_enable           | bool              | true                |
| ultra_quantity         | uint              | 7                   |
| oba_bottom_distance    | float (m)         | 0.05                |
| oba_front_distance     | float (m)         | 0.15                |
| oba_side_distance      | float (m)         | 0.15                |

**❗ Attention**

- rc_max_speed need <= motion_max_speed
- rc_max_angle_speed need <= motion_max_angle_speed

### Parameters Configuration

Change qrb_ros_robot_base/config/robot_base.yaml

```bash
/qrb_robot_base_manager:
  ros__parameters:
    ultra_enable: true
    rc_enable: true
    motion_tf_enable: false
    # other parameters
```
Relaunch ROS node

```bash
ros2 launch qrb_ros_robot_base robot_base.launch.py
```

### Robot Models

Change robot model with environment variable:

```bash
export ROBOT_BASE_MODEL=robot_base_mini
```
Current support robot models:
- Standard Robot base: `robot_base` (default)
- Circle Robot base: `robot_base_mini`
