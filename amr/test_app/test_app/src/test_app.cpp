/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include <stdio.h>
#include "../include/amr_manager.hpp"
#include <unistd.h>
#include <stdlib.h>
#include <arpa/inet.h>
#include <sys/un.h>

#define WINDOW_WIDTH 1200
#define WINDOW_HEIGHT 700

#define BUTTON_START_X 10
#define BUTTON_START_Y 10
#define BUTTON_INTERVAL_X 500
#define BUTTON_INTERVAL_Y 50

#define INPUT_TEXT_SIZE 1024

using namespace amr_api;
using namespace std;

class AMRManager* amr_manager = NULL;

static char input_text[INPUT_TEXT_SIZE] ;

static bool enable_developer_mode = false;

static void show_text();

static void motion_pose_changed(amr_pose pose)
{
}

static void command_status_changed(Command cmd, CmdStatus result)
{
}

static void amr_status_changed(status_info info)
{
}

static bool check_amr_manager()
{
  return true;
}

static bool check_input_text()
{
  return true;
}

static int get_goal(double* goal)
{
  int goal_count = 0;
  return goal_count;
}

static void get_narrow_area(narrow_area& area)
{
}

static void get_marked_point(amr_pose& point)
{
}

static int get_narrow_area_id()
{
  return 0;
}

static void get_amr_pose(amr_pose& point)
{
}

//API for c
using namespace amr_api_c;
static void call_init_amr_api_c()
{
}

//API for c++
static void call_init_amr_api()
{
}

static void call_release_amr_api()
{
}

static void call_get_map_api()
{
}

static void call_get_amr_pose_api()
{
}

static void call_get_amr_status_api()
{
}

static void call_register_amr_motion_path_cb_api()
{
}

static void call_register_command_status_cb_api()
{
}

static void call_register_amr_status_cb_api()
{
}

static void call_enable_developer_mode_api()
{
}

static void call_me_completed_api()
{
}

static void call_send_me_cmd_api()
{
}

static void call_send_ae_cmd_api()
{
}

static void call_send_p2p_cmd_api()
{
}

static void call_send_follow_path_cmd_api()
{
}

static void call_send_cancel_subcmd_api()
{
}

static void call_send_pause_subcmd_api()
{
}

static void call_send_resume_subcmd_api()
{
}

static void call_add_marked_narrow_area_api()
{
}

static void call_add_marked_point_api()
{
}

static void call_get_marked_narrow_area_list_api()
{
}

static void call_get_marked_point_list_api()
{
}

static void call_delete_marked_narrow_area_api()
{
}

static void call_delete_marked_point_api()
{
}

void loadlib()
{
}

int main(int argc, char **argv)
{
  int result;

  g_print("Starting\n");
  loadlib();

  return result;
}