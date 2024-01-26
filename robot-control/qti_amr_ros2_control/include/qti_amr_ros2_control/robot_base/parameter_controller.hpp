/* Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

/** qti motor control IPC header **/

#ifndef __QTI_MC_IPC_H
#define __QTI_MC_IPC_H

#include <limits>
#include <vector>
#include <string>
#include <cstring>
#include <sstream>
#include <iostream>
#include <fstream>
#include <stdio.h>
#include <unistd.h>
#include <fcntl.h>

#define STANDARD_FRAME_HEADER (0X7B)
#define STANDARD_FRAME_TRAILER (0X7D)
#define EXTEND_FRAME_HEADER (0XFB)
#define EXTEND_FRAME_TRAILER (0XFD)

#define IPC_VERSION       (0X01)
#define TIME_LOOP_NUM     (10)

#define STANDARD_FRAME_LEN  (sizeof(struct standard_frame_s))
#define EXTEND_FRAME_LEN  (sizeof(struct extend_frame_s))

#define MCB_TIME_OFFSET (10) /*if  RB5 & MCB time offset more than 10ms, trigger time sync. */

struct standard_frame_s
{
    uint8_t frame_header;
    uint8_t cmd;
    uint8_t reserved;
    uint8_t data1;
    uint8_t data2;
    uint8_t data3;
    uint8_t data4;
    uint8_t data5;
    uint8_t data6;
    uint8_t check_sum;
    uint8_t frame_tail;

    standard_frame_s()
    {
        frame_header = STANDARD_FRAME_HEADER;
        frame_tail = STANDARD_FRAME_TRAILER;
    };

    standard_frame_s(uint8_t command)
    {
        cmd = command;
        frame_header = STANDARD_FRAME_HEADER;
        frame_tail = STANDARD_FRAME_TRAILER;
    };
};

struct extend_frame_s
{
    uint8_t frame_header;
    uint8_t cmd;
    uint8_t data1;
    uint8_t data2;
    uint8_t data3;
    uint8_t data4;
    uint8_t data5;
    uint8_t data6;
    uint8_t data7;
    uint8_t data8;
    uint8_t data9;
    uint8_t data10;
    uint8_t data11;
    uint8_t data12;
    uint8_t data13;
    uint8_t data14;
    uint8_t data15;
    uint8_t data16;
    uint8_t data17;
    uint8_t data18;
    uint8_t check_sum;
    uint8_t frame_tail;

    extend_frame_s()
    {
        frame_header = EXTEND_FRAME_HEADER;
        frame_tail = EXTEND_FRAME_TRAILER;
    };

    extend_frame_s(uint8_t command)
    {
        cmd = command;
        frame_header = EXTEND_FRAME_HEADER;
        frame_tail = EXTEND_FRAME_TRAILER;
    };
};

enum frame_command
{
    Cmd_SpeedControl =0x01,
    Cmd_TimeLoop,
    Cmd_SetTime,
    Cmd_RequestTimeSync,
    CMD_PARAMETER_DOWNLOAD,
    CMD_CONTROL_MODE_SWITCH,
    CMD_POSITION_SET,
    CMD_ANGLE_SET,
    CMD_QUICK_STOP_ENABLE,
    Cmd_GetTime = 0x41,
    Cmd_ChargStatus,
    Cmd_ExceptionStatus,
    CMD_CAR_TYPE_GET,
    CMD_RESET_STATUS,
    CMD_CONTROL_MODE_STATUS,
    Cmd_IMU = 0xF1,
    Cmd_Odom,
    CMD_POSITION_ODOM,
};

enum ros_subcommand
{
    CMD_CAR_TYPE_SET,
    CMD_MAX_VX_SET,
    CMD_MAX_VZ_SET,
    CMD_POS_MAX_VX_SET,
    CMD_POS_MAX_VZ_SET,
    CMD_ENABLE_RC,
    CMD_PARAMETER_DONE = 0xFF,
};

enum ROS_PARA_DOWNLOAD_STATE
{
    STATE_WAIT,
    STATE_CAR_TYPE,
    STATE_MAX_VX,
    STATE_MAX_VZ,
    STATE_POS_MAX_VX,
    STATE_POS_MAX_VZ,
    STATE_ENABLE_RC,
    STATE_PARA_DONE,
    STATE_TIME_SYNC,
};

#define CAR_CHAR_LEN 20
#define MCB_RESET_MAGIC_CMD 0x7102

enum CAR_PARAMETER_LIST
{
    CAR_TYPE,
    VX_MAX,
    VZ_MAX,
    VX_POS_MAX,
    VZ_POS_MAX,
    RC_ENABLE,
    PARAM_DONE,
    CAR_PARAMETER_NUM,
};

#endif