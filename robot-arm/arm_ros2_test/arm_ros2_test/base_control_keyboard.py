# Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
# SPDX-License-Identifier: BSD-3-Clause-Clear

import sys
import threading

import rclpy

from qti_arm_interfaces.srv import ArmMoveTcpPose
from qti_arm_interfaces.srv import ArmGetMode
from qti_arm_interfaces.srv import ArmTargetReachable
from qti_arm_interfaces.srv import ArmGetTcpPose
from qti_arm_interfaces.srv import ArmSetMode

if sys.platform == 'win32':
    import msvcrt
else:
    import termios
    import tty

msg = """
This node takes keypresses from the keyboard and publishes them
as Twist/TwistStamped messages. It works best with a US keyboard layout.
---------------------------------------------------------------

1 : get arm mode (0:offline,1:controlling, 2:teaching)
2 : get arm tcp pose
3 : enable controlling mode
4 : enable teaching mode
5 : check arm target reachable[0.128688,-0.337827,0.764262,2.728567,1.360365,1.503259]
6 : move arm joint[0.133768,-0.269089,0.819442,-0.746853,1.545852,-1.979675]
7 : move arm joint[0.128688,-0.337827,0.764262,2.728567,1.360365,1.503259]
8 : arm offline

CTRL-C to quit
"""

controlModeBindings = {
    '1': (0, 'get arm mode'),
    '2': (1, 'get arm tcp pose'),
    '3': (2, 'enable controlling mode'),
    '4': (3, 'disable teaching mode'),
    '5': (4, 'check arm target reachable'),
    '6': (5, 'move arm joint'),
    '7': (6, 'move arm joint'),
    '8': (7, 'offline arm'),
}

target_reach=[0.128688,-0.337827,0.764262,2.728567,1.360365,1.503259]

target_move_1=[-0.085685,-0.287539,0.819792,-0.725475,1.543431,-2.710246]

target_move_2=[0.128688,-0.337827,0.764262,2.728567,1.360365,1.503259]
def getKey(settings):
    if sys.platform == 'win32':
        # getwch() returns a string on Windows
        key = msvcrt.getwch()
    else:
        tty.setraw(sys.stdin.fileno())
        # sys.stdin.read() returns a string on Linux
        key = sys.stdin.read(1)
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
    return key


def saveTerminalSettings():
    if sys.platform == 'win32':
        return None
    return termios.tcgetattr(sys.stdin)


def restoreTerminalSettings(old_settings):
    if sys.platform == 'win32':
        return
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)

def main():
    settings = saveTerminalSettings()

    rclpy.init()

    node = rclpy.create_node('base_control_keyboard')

    namespace = ''

    move_joint_client = node.create_client(ArmMoveTcpPose, '{}arm_move_tcp_pose'.format(namespace))
    get_state_client = node.create_client(ArmGetMode, '{}arm_get_mode'.format(namespace))
    target_reachable_client = node.create_client(ArmTargetReachable, '{}arm_target_reachable'.format(namespace))
    get_tcp_pose_client = node.create_client(ArmGetTcpPose, '{}arm_get_tcp_pose'.format(namespace))
    control_mode_client = node.create_client(ArmSetMode, '{}arm_set_mode'.format(namespace))

    spinner = threading.Thread(target=rclpy.spin, args=(node,))
    spinner.start()

    try:
        print(msg)
        while True:
            key = getKey(settings)
            if key in controlModeBindings.keys():
                
                # get arm state
                if key == '1':
                  print('get arm mode start... ', end='', flush=True)
                  while not get_state_client.wait_for_service(timeout_sec=3.0):
                      print('state service not available, waiting again...')
                  req = ArmGetMode.Request()
                  resp = get_state_client.call(req)
                  print('success, mode: %d' % resp.result)
                  continue

                # get arm tcp pose
                if key == '2':
                  while not get_tcp_pose_client.wait_for_service(timeout_sec=3.0):
                    print('get_tcp_pose service not available, waiting again...')
                  req = ArmGetTcpPose.Request()
                  resp = get_tcp_pose_client.call(req)
                  print("success x=%f,y=%f,z=%f,rx=%f,ry=%f,rz=%f." % (resp.x, resp.y,resp.z,resp.rx,resp.ry,resp.rz))
                  continue

                # enable controlling mode
                if key == '3':
                  mode = 1;
                  print('enable controlling mode ...')
                  while not control_mode_client.wait_for_service(timeout_sec=3.0):
                    print('teach_mode service not available, waiting again...')
                  req = ArmSetMode.Request()
                  req.control_mode = mode;
                  control_mode_client.call(req)
                  print("success")
                  continue

                # enable teaching mode
                if key == '4':
                  mode = 2;
                  print('enable teaching mode ...')
                  while not control_mode_client.wait_for_service(timeout_sec=3.0):
                    print('teach_mode service not available, waiting again...')
                  req = ArmSetMode.Request()
                  req.control_mode = mode;
                  control_mode_client.call(req)
                  print("success")
                  continue

                # check arm target reachable
                if key == '5':
                  while not target_reachable_client.wait_for_service(timeout_sec=3.0):
                    print('target_reachable service not available, waiting again...')
                  req = ArmTargetReachable.Request()
                  req.x = target_reach[0]
                  req.y = target_reach[1]
                  req.z = target_reach[2]
                  req.rx = target_reach[3]
                  req.ry = target_reach[4]
                  req.rz = target_reach[5]
                  print("send target x=%f,y=%f,z=%f,rx=%f,ry=%f,rz=%f." % (req.x, req.y,req.z,req.rx,req.ry,req.rz))
                  resp = target_reachable_client.call(req)
                  print("success : result=%d." % (resp.result))
                  continue

                # move arm joint
                if key == '6':
                  while not move_joint_client.wait_for_service(timeout_sec=3.0):
                    print('move_joint service not available, waiting again...')
                  req = ArmMoveTcpPose.Request()
                  req.x = target_move_1[0]
                  req.y = target_move_1[1]
                  req.z = target_move_1[2]
                  req.rx = target_move_1[3]
                  req.ry = target_move_1[4]
                  req.rz = target_move_1[5]
                  print("send target x=%f,y=%f,z=%f,rx=%f,ry=%f,rz=%f." % (req.x, req.y,req.z,req.rx,req.ry,req.rz))
                  resp = move_joint_client.call(req)
                  print("success result=%d." % (resp.result))
                  continue

                # move arm joint
                if key == '7':
                  while not move_joint_client.wait_for_service(timeout_sec=3.0):
                    print('move_joint service not available, waiting again...')
                  req = ArmMoveTcpPose.Request()
                  req.x = target_move_2[0]
                  req.y = target_move_2[1]
                  req.z = target_move_2[2]
                  req.rx = target_move_2[3]
                  req.ry = target_move_2[4]
                  req.rz = target_move_2[5]
                  print("send target x=%f,y=%f,z=%f,rx=%f,ry=%f,rz=%f." % (req.x, req.y,req.z,req.rx,req.ry,req.rz))
                  resp = move_joint_client.call(req)
                  print("success result=%d." % (resp.result))
                  continue
                 
                 # arm offline
                if key == '8':
                  mode = 0;
                  print('arm offline...')
                  while not control_mode_client.wait_for_service(timeout_sec=3.0):
                    print('control_mode service not available, waiting again...')
                  req = ArmSetMode.Request()
                  req.control_mode = mode;
                  control_mode_client.call(req)
                  print("success")
                  continue

                #exit
            elif key == '\x03':
                  print("exit process.")
                  break

    except Exception as e:
        print(e)

    finally:

        rclpy.shutdown()
        spinner.join()

        restoreTerminalSettings(settings)

if __name__ == '__main__':
    main()
