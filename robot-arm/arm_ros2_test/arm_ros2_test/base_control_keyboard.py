# Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
# SPDX-License-Identifier: BSD-3-Clause-Clear

import sys
import threading

import rclpy

from qti_arm_interfaces.srv import ArmMoveJ
from qti_arm_interfaces.srv import ArmState
from qti_arm_interfaces.srv import ArmTargetReachable
from qti_arm_interfaces.srv import ArmTcpPose
from qti_arm_interfaces.srv import ArmTeachMode

if sys.platform == 'win32':
    import msvcrt
else:
    import termios
    import tty

msg = """
This node takes keypresses from the keyboard and publishes them
as Twist/TwistStamped messages. It works best with a US keyboard layout.
---------------------------------------------------------------

1 : get arm state
2 : get arm tcp pose
3 : enable teach mode
4 : disable teach mode
5 : check arm target reachable[0.128688,-0.337827,0.764262,2.728567,1.360365,1.503259]
6 : move arm joint[0.133768,-0.269089,0.819442,-0.746853,1.545852,-1.979675]
7 : move arm joint[0.128688,-0.337827,0.764262,2.728567,1.360365,1.503259]

CTRL-C to quit
"""

controlModeBindings = {
    '1': (0, 'get arm state'),
    '2': (1, 'get arm tcp pose'),
    '3': (2, 'enable teach mode'),
    '4': (3, 'disable teach mode'),
    '5': (4, 'check arm target reachable'),
    '6': (5, 'move arm joint'),
    '7': (6, 'move arm joint'),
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

    move_joint_client = node.create_client(ArmMoveJ, '{}arm_move_joint'.format(namespace))
    get_state_client = node.create_client(ArmState, '{}arm_state'.format(namespace))
    target_reachable_client = node.create_client(ArmTargetReachable, '{}arm_target_reachable'.format(namespace))
    get_tcp_pose_client = node.create_client(ArmTcpPose, '{}arm_get_pose'.format(namespace))
    teach_mode_client = node.create_client(ArmTeachMode, '{}arm_teach_mode'.format(namespace))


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
                  req = ArmState.Request()
                  resp = get_state_client.call(req)
                  mode_str = 'disable'
                  if 1 == resp.result:
                    mode_str = "enable"
                  print('success, mode: {}'.format(mode_str))
                  continue

                # get arm tcp pose
                if key == '2':
                  while not get_tcp_pose_client.wait_for_service(timeout_sec=3.0):
                    print('get_tcp_pose service not available, waiting again...')
                  req = ArmTcpPose.Request()
                  resp = get_tcp_pose_client.call(req)
                  print("success x=%f,y=%f,z=%f,rx=%f,ry=%f,rz=%f." % (resp.x, resp.y,resp.z,resp.rx,resp.ry,resp.rz))
                  continue

                # enable teach mode
                if key == '3':
                  mode = True;
                  print('enable teach mode ...')
                  while not teach_mode_client.wait_for_service(timeout_sec=3.0):
                    print('teach_mode service not available, waiting again...')
                  req = ArmTeachMode.Request()
                  req.enable = mode;
                  teach_mode_client.call(req)
                  print("success")
                  continue

                # disable teach mode
                if key == '4':
                  mode = False;
                  print('disable teach mode ...')
                  while not teach_mode_client.wait_for_service(timeout_sec=3.0):
                    print('teach_mode service not available, waiting again...')
                  req = ArmTeachMode.Request()
                  req.enable = mode;
                  teach_mode_client.call(req)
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
                  req = ArmMoveJ.Request()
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
                  req = ArmMoveJ.Request()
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
