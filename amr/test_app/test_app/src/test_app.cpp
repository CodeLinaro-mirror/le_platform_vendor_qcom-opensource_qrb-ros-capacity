/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include <stdio.h>
#include <gtk/gtk.h>
#include <dlfcn.h>
#include "../include/amr_manager.hpp"

#include <unistd.h>
#include <stdlib.h>
#include <arpa/inet.h>
#include <sys/un.h>

#include <math.h>

#define WINDOW_WIDTH 1000
#define WINDOW_HEIGHT 700

#define BUTTON_START_X 10
#define BUTTON_START_Y 10
#define BUTTON_INTERVAL_X 400
#define BUTTON_INTERVAL_Y 40

#define INPUT_TEXT_SIZE 1024 * 10

using namespace amr_api;
using namespace std;

class AMRManager* amr_manager = NULL;

static char input_text[INPUT_TEXT_SIZE];
static GtkTextBuffer* init_amr_text_view;
static GtkTextBuffer* release_amr_text_view;
static GtkTextBuffer* map_text_view;
static GtkTextBuffer* amr_pose_text_view;
static GtkTextBuffer* amr_status_text_view;
static GtkTextBuffer* motion_path_cb_text_view;
static GtkTextBuffer* command_status_cb_text_view;
static GtkTextBuffer* amr_status_cb_text_view;
static GtkTextBuffer* devleoper_mode_text_view;
static GtkTextBuffer* me_completed_text_view;
static GtkTextBuffer* charging_text_view;
static GtkTextBuffer* finish_demo_text_view;

static GtkTextBuffer* send_me_cmd_text_view;
static GtkTextBuffer* send_ae_cmd_text_view;
static GtkTextBuffer* send_p2p_cmd_text_view;
static GtkTextBuffer* send_follow_path_cmd_text_view;
static GtkTextBuffer* send_cancel_subcmd_text_view;
static GtkTextBuffer* send_pause_subcmd_text_view;
static GtkTextBuffer* send_resume_subcmd_text_view;
static GtkTextBuffer* add_marked_narrow_area_text_view;
static GtkTextBuffer* add_marked_point_text_view;
static GtkTextBuffer* get_marked_narrow_area_list_text_view;
static GtkTextBuffer* get_marked_point_list_text_view;
static GtkTextBuffer* delete_marked_narrow_area_text_view;
static GtkTextBuffer* delete_marked_point_text_view;
static GtkTextBuffer* change_mode_text_view;
static GtkTextBuffer* check_anchor_point_text_view;
static GtkTextBuffer* adjust_angle_text_view;
static GtkTextBuffer* adjust_linear_odom_text_view;
static GtkTextBuffer* waypoint_count_text_view;
static GtkTextBuffer* generate_follow_path_text_view;
static GtkTextBuffer* remove_follow_path_text_view;

static GCond* cond_ = g_cond_new();
static GMutex* mutex_ = g_mutex_new();

static bool enable_developer_mode = false;
static bool show_demo = false;
static bool p2p_return_val = false;
static amr_pose follow_path[255];
static uint8_t waypoint_count = 0;

static void show_text(GtkTextBuffer *buffer, gchar* msg);
static void async_show_text(GtkTextBuffer *buffer, gchar* msg);

static void motion_pose_changed(amr_pose pose)
{
  double x = pose.x;
  double y = pose.y;
  double angle = pose.angle;
  printf("motion_pose_changed, pose_x:%lf, pose_y:%lf, pose_angle:%lf\n", x, y, angle);
  gchar* msg = g_strdup_printf("%.2f, %.2f, %.2f", x, y, angle);

  async_show_text(motion_path_cb_text_view, msg);

  g_free(msg);
}

static void command_status_changed(Command cmd, CmdStatus result)
{
  gchar* cmd_str;
  gchar* res_str;
  if(cmd == Command::ME) {
    cmd_str = g_strdup_printf("ME");
  } else if(cmd == Command::AE) {
    cmd_str = g_strdup_printf("AE");
  } else if(cmd == Command::P2PNav) {
    cmd_str = g_strdup_printf("P2PNav");
  } else if(cmd == Command::FollowPath) {
    cmd_str = g_strdup_printf("FollowPath");
  }

  if(result == CmdStatus::SUCCEEDED) {
    res_str = g_strdup_printf("true");
  } else {
    res_str = g_strdup_printf("false");
  }

  printf("finish %s, result:%s\n", cmd_str, res_str);
  gchar* msg = g_strdup_printf("finish %s, res=%s",
        cmd_str, res_str);

  async_show_text(command_status_cb_text_view, msg);

  g_free(msg);
}

static void amr_status_changed(status_info info)
{
  uint8_t status_id = info.status_id;
  printf("amr_state_changed, status_id:%d\n", status_id);
  gchar* msg;

  switch((StatusID)status_id) {
    case StatusID::AMR_Exception:
    {
      printf("amr_exception_changed, exception:%d, error_code:%d\n",
        info.amr_exception ? 1: 0, info.error_code);
      msg = g_strdup_printf("exception:%d, error_code:%d",
        info.amr_exception ? 1: 0, info.error_code);
      break;
    }
    case StatusID::Battery_Level:
    {
      printf("amr_battery_changed, battery_Level:%d\n",
        info.battery_level);
      msg = g_strdup_printf("battery_Level:%d",
        info.battery_level);
      break;
    }
    case StatusID::State_Machine:
    {
      gchar* state = StringUtil::state_to_string(info.current_state);
      printf("amr_state_changed, state:%s\n", state);
      msg = g_strdup_printf("%s", state);
      break;
    }
    case StatusID::Map:
      printf("amr_amp_changed, width:%d, height:%d, resolution:%f\n",
        info.map_width, info.map_height, info.map_resolution);
      msg = g_strdup_printf("map w:%d, h:%d, r:%f",
        info.map_width, info.map_height, info.map_resolution);
      break;
    case StatusID::Wheel:
      printf("amr_wheel_changed,linear_vel(%.2f,%.2f,%.2f),linear_acc(%.2f,%.2f,%.2f),"
             "angular_vel(%.2f,%.2f,%.2f),angular_acc(%.2f,%.2f,%.2f),mileage(%.2f)\n",
        info.linear_vel_x, info.linear_vel_y, info.linear_vel_z,
        info.linear_acc_x, info.linear_acc_y, info.linear_acc_z,
        info.angular_vel_x, info.angular_vel_y, info.angular_vel_z,
        info.angular_acc_x, info.angular_acc_y, info.angular_acc_z,
        info.mileage);
      msg = g_strdup_printf("linear_vel(%.2f,%.2f,%.2f),linear_acc(%.2f,%.2f,%.2f),"
            "angular_vel(%.2f,%.2f,%.2f),angular_acc(%.2f,%.2f,%.2f),mileage(%.2f)",
        info.linear_vel_x, info.linear_vel_y, info.linear_vel_z,
        info.linear_acc_x, info.linear_acc_y, info.linear_acc_z,
        info.angular_vel_x, info.angular_vel_y, info.angular_vel_z,
        info.angular_acc_x, info.angular_acc_y, info.angular_acc_z,
        info.mileage);
      break;
    default:
      return;
  }
  async_show_text(amr_status_cb_text_view, msg);

  g_free(msg);
}

static bool check_amr_manager()
{
  if (amr_manager) {
    return true;
  } else {
    return false;
    g_print("amr manager is null\n");
  }
}

static bool check_input_text()
{
  int len = strlen(input_text);
  if (len == 0) {
    g_print("input text is 0\n");
    return false;
  }
  return true;
}

static int get_goal(double* goal)
{
  char goal_buf[20];
  int j = 0;
  int goal_count = 0;

  memset(goal_buf, 0, 20);

  int input_len = strlen(input_text);
  g_print("input_len = %d\n", input_len);
  for(int i = 0; i < input_len; i++) {
    char tmp = input_text[i];
    if (tmp != ',') {
      goal_buf[j] = tmp;
      j++;
    } else if (tmp == ',') {
      double result = atof(goal_buf);
      goal[goal_count] = result;
      goal_count++;
      j = 0;
      memset(goal_buf, 0, 20);
    }
  }
  if (goal_count == 0) {
    return goal_count;
  }
  double result = atof(goal_buf);
  g_print("goal val=%f\n", result);
  goal[goal_count] = result;
  goal_count++;
  g_print("goal_count=%d\n", goal_count);
  return goal_count;
}

static int get_follow_path(double* path)
{
  int count = 0;

  g_print("waypoint_count = %d\n", waypoint_count);
  for(int i = 0; i < waypoint_count; i++) {
    amr_pose waypoint = follow_path[i];
    path[count] = waypoint.x;
    count++;
    path[count] = waypoint.y;
    count++;
    path[count] = waypoint.angle;
    count++;
  }
  g_print("path count=%d\n", count);
  return count;
}

static void get_narrow_area(narrow_area& area)
{
  char double_tmp[20];
  double buffer[8];
  int j = 0;
  int count = 0;

  memset(double_tmp, 0, 20);

  int input_len = strlen(input_text);
  g_print("input_len = %d\n", input_len);
  for(int i = 0; i < input_len; i++) {
    char tmp = input_text[i];
    if (tmp != ',') {
      double_tmp[j] = tmp;
      j++;
    } else if (tmp == ',') {
      double result = atof(double_tmp);
      buffer[count] = result;
      count++;
      j = 0;
      memset(double_tmp, 0, 20);
    }
  }
  if (count == 0) {
    return;
  }
  double result = atof(double_tmp);
  g_print("buffer val=%f\n", result);
  buffer[count] = result;
  count++;
  g_print("count=%d\n", count);

  if (count != 8) {
    g_print("narrow area size(%d) is invalid\n", count);
    return;
  }

  area.x1 = buffer[0];
  area.y1 = buffer[1];
  area.x2 = buffer[2];
  area.y2 = buffer[3];
  area.x3 = buffer[4];
  area.y3 = buffer[5];
  area.x4 = buffer[6];
  area.y4 = buffer[7];
}

static int get_input_text_separator_count()
{
  int count = 0;
  int input_len = strlen(input_text);
  for(int i = 0; i < input_len; i++) {
    char tmp = input_text[i];
    if (tmp == ',') {
      count++;
    }
  }
  return count;
}

static void get_points(amr_pose& point1, amr_pose& point2)
{
  char double_tmp[20];
  double buffer[6];
  int j = 0;
  int count = 0;

  memset(double_tmp, 0, 20);

  int input_len = strlen(input_text);
  g_print("input_len = %d\n", input_len);
  for(int i = 0; i < input_len; i++) {
    char tmp = input_text[i];
    if (tmp != ',') {
      double_tmp[j] = tmp;
      j++;
    } else if (tmp == ',') {
      double result = atof(double_tmp);
      buffer[count] = result;
      count++;
      j = 0;
      memset(double_tmp, 0, 20);
    }
  }
  if (count == 0) {
    return;
  }
  double result = atof(double_tmp);
  g_print("buffer val=%f\n", result);
  buffer[count] = result;
  count++;
  g_print("count=%d\n", count);

  if (count != 6) {
    g_print("narrow info size(%d) is invalid\n", count);
    return;
  }

  point1.x = buffer[0];
  point1.y = buffer[1];
  point1.angle = buffer[2];
  point2.x = buffer[3];
  point2.y = buffer[4];
  point2.angle = buffer[5];
}

/*                ^ y
  C ______________|______________ B
    |             |             | ^
    |             |             | | r
    |<--r-->      |      <--r-->| v
  --|-------.-----|-----.-------|------> x
    |      P1  center   P2      |
    |             |             |
    |             |             |
  D ----------------------------  A
*/
static void generate_narrow_area(amr_pose& point1, amr_pose& point2, narrow_area& area)
{
  double amr_width = 0.3;  //meter
  double r = amr_width / 2;

  //on world map
  double center_x = (point1.x + point2.x) / 2;
  double center_y = (point1.y + point2.y) / 2;
  double theta = atan((point2.y - point1.y) / (point2.x - point1.x));

  //on new
  double dist = sqrt((point1.x - point2.x) * (point1.x - point2.x) +
                     (point1.y - point2.y) * (point1.y - point2.y));
  double A_x = dist/2 + r;
  double A_y = -r;
  double B_x = dist/2 + r;
  double B_y = r;
  double C_x = -dist/2 - r;
  double C_y = r;
  double D_x = -dist/2 - r;
  double D_y = -r;

  //world map
  double world_A_x = center_x + A_x * cos(theta) - A_y * sin(theta);
  double world_A_y = center_y + A_x * sin(theta) + A_y * cos(theta);

  double world_B_x = center_x + B_x * cos(theta) - B_y * sin(theta);
  double world_B_y = center_y + B_x * sin(theta) + B_y * cos(theta);

  double world_C_x = center_x + C_x * cos(theta) - C_y * sin(theta);
  double world_C_y = center_y + C_x * sin(theta) + C_y * cos(theta);

  double world_D_x = center_x + D_x * cos(theta) - D_y * sin(theta);
  double world_D_y = center_y + D_x * sin(theta) + D_y * cos(theta);

  area.x1 = world_A_x;
  area.y1 = world_A_y;
  area.x2 = world_B_x;
  area.y2 = world_B_y;
  area.x3 = world_C_x;
  area.y3 = world_C_y;
  area.x4 = world_D_x;
  area.y4 = world_D_y;
}

static void get_point(amr_pose& point)
{
  char double_tmp[20];
  double buffer[3];
  int j = 0;
  int count = 0;

  memset(double_tmp, 0, 20);

  int input_len = strlen(input_text);
  g_print("input_len = %d\n", input_len);
  for(int i = 0; i < input_len; i++) {
    char tmp = input_text[i];
    if (tmp != ',') {
      double_tmp[j] = tmp;
      j++;
    } else if (tmp == ',') {
      double result = atof(double_tmp);
      buffer[count] = result;
      count++;
      j = 0;
      memset(double_tmp, 0, 20);
    }
  }
  if (count == 0) {
    return;
  }
  double result = atof(double_tmp);
  g_print("buffer val=%f\n", result);
  buffer[count] = result;
  count++;
  g_print("count=%d\n", count);

  if (count != 3) {
    g_print("marked point size(%d) is invalid\n", count);
    return;
  }

  point.x = buffer[0];
  point.y = buffer[1];
  point.angle = buffer[2];
}

static int get_narrow_area_id()
{
  int result = atoi(input_text);
  return result;
}

static int get_follow_path_id()
{
  int result = atoi(input_text);
  return result;
}

static int get_mode()
{
  int result = atoi(input_text);
  return result;
}

static double get_angle_or_linear_odom()
{
  double result = atof(input_text);
  return result;
}

static void show_text(GtkTextBuffer *buffer, gchar* msg)
{
  GtkTextIter start, end;
  gtk_text_buffer_get_bounds(buffer, &start, &end);
  gtk_text_buffer_delete(buffer, &start, &end);
  gtk_text_buffer_insert(buffer, &start, msg, -1);
}

static void async_show_text(GtkTextBuffer *buffer, gchar* msg)
{
  gdk_threads_enter();
  GtkTextIter start, end;
  gtk_text_buffer_get_bounds(buffer, &start, &end);
  gtk_text_buffer_delete(buffer, &start, &end);
  gtk_text_buffer_insert(buffer, &start, msg, -1);
  gdk_threads_leave();
}

static gchar* get_amr_state(status_info& info)
{
  gchar* result;
  /*result = g_strdup_printf("amr status:%d,%d,%d,%f,%f,%f,%d,%d,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%d,%d,%lf",
           info.status_id,
           info.amr_exception,
           info.error_code,
           info.pose_point_x,
           info.pose_point_y,
           info.pose_point_z,
           info.current_state,
           info.battery_level,
           info.linear_vel_x,
           info.linear_vel_y,
           info.linear_vel_z,
           info.linear_acc_x,
           info.linear_acc_y,
           info.linear_acc_z,
           info.angular_vel_x,
           info.angular_vel_y,
           info.angular_vel_z,
           info.angular_acc_x,
           info.angular_acc_y,
           info.angular_acc_z,
           info.map_resolution,
           info.map_width,
           info.map_height,
           info.mileage);*/
  result = g_strdup_printf("state:%s", StringUtil::state_to_string(info.current_state));
  return result;
}

static gchar* get_marked_narrow_area_list(narrow_area* list, uint32_t len)
{
  gchar* result;
  char str[1024];
  gchar* tmp;
  for(uint32_t i = 0; i < len; i++) {
    uint32_t id = list->id;
    double x1 = list->x1;
    double y1 = list->y1;
    double x2 = list->x2;
    double y2 = list->y2;
    double x3 = list->x3;
    double y3 = list->y3;
    double x4 = list->x4;
    double y4 = list->y4;
    list++;
    tmp = g_strdup_printf("(%d,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f)\n",
         id,x1,y1,x2,y2,x3,y3,x4,y4);
    g_strlcat(str, tmp, 1024);
  }
  result = g_strdup_printf("narrow_area:%s", str);
  return result;
}

static gchar* get_marked_point_list(amr_pose* list)
{
  gchar* result;

  result = g_strdup_printf("marked point:(%.2f,%.2f,%.2f),(%.2f,%.2f,%.2f)",
           list->x, list->y, list->angle,
           (list+1)->x, (list+1)->y, (list+1)->angle);
  return result;
}

static void call_init_amr_api()
{
  if (check_amr_manager()) {
    bool result = amr_manager->init_amr();
    gchar* msg;
    if (result) {
        g_print("Init amr success\n");
        msg = g_strdup_printf("Init amr success");
        show_text(init_amr_text_view, msg);
    } else {
        g_print("Init amr failed\n");
        msg = g_strdup_printf("Init amr failed");
        show_text(init_amr_text_view, msg);
    }
    g_free(msg);
  }
}

static void call_release_amr_api()
{
  if (check_amr_manager()) {
    bool result = amr_manager->release_amr();
    gchar* msg;
    if (result) {
        g_print("Release amr success\n");
        msg = g_strdup_printf("Release amr success");
        show_text(release_amr_text_view, msg);
    } else {
        g_print("Release amr failed\n");
        msg = g_strdup_printf("Release amr failed");
        show_text(release_amr_text_view, msg);
    }
    g_free(msg);
  }
}

static void call_get_map_api()
{
  if (check_amr_manager()) {
    grid_map map;
    gchar* msg;
    int8_t data[1024*1024];
    map.data = data;
    bool result = amr_manager->get_map(map);
    if (result) {
        g_print("Get map success\n");
        uint32_t w = map.width;
        uint32_t h = map.height;
        float r = map.resolution;
        msg = g_strdup_printf("map:%d,%d,%f", w, h, r);
        show_text(map_text_view, msg);
        amr_manager->save_map(map);
    } else {
        g_print("Get map failed\n");
        msg = g_strdup_printf("Get map failed");
        show_text(map_text_view, msg);
    }
    g_free(msg);
  }
}

static void call_get_amr_pose_api()
{
  if (check_amr_manager()) {
    amr_pose pose;
    gchar* msg;
    bool result = amr_manager->get_amr_pose(pose);
    if (result) {
        g_print("Get amr pose success\n");
        double x = pose.x;
        double y = pose.y;
        double angle = pose.angle;
        msg = g_strdup_printf("%.2f, %.2f, %.2f", x, y, angle);
        show_text(amr_pose_text_view, msg);
    } else {
        g_print("Get amr pose failed\n");
        msg = g_strdup_printf("Get amr pose failed");
        show_text(amr_pose_text_view, msg);
    }
    g_free(msg);
  }
}

static void call_get_amr_status_api()
{
  if (check_amr_manager()) {
    status_info info;
    gchar* msg;
    bool result = amr_manager->get_amr_status(info);
    if (result) {
        g_print("Get amr status success\n");
        msg = get_amr_state(info);
        show_text(amr_status_text_view, msg);
    } else {
        g_print("Get amr status failed\n");
        msg = g_strdup_printf("Get amr status failed");
        show_text(amr_status_text_view, msg);
    }
    g_free(msg);
  }
}

static void call_register_amr_motion_path_cb_api()
{
  if (check_amr_manager()) {
    amr_manager->register_amr_motion_path_cb(motion_pose_changed);
    g_print("register amr motion path cb success\n");
  }
  gchar* msg = g_strdup_printf("success");
  show_text(motion_path_cb_text_view, msg);
  g_free(msg);
}

static void call_register_command_status_cb_api()
{
  if (check_amr_manager()) {
    amr_manager->register_command_status_cb(command_status_changed);
    g_print("register command status cb success\n");
  }
  gchar* msg = g_strdup_printf("success");
  show_text(command_status_cb_text_view, msg);
  g_free(msg);
}

static void call_register_amr_status_cb_api()
{
  if (check_amr_manager()) {
    amr_manager->register_amr_status_cb(amr_status_changed);
    g_print("register amr status cb success\n");
  }
  gchar* msg = g_strdup_printf("success");
  show_text(amr_status_cb_text_view, msg);
  g_free(msg);
}

static void call_enable_developer_mode_api()
{
  if (check_amr_manager()) {
    if (enable_developer_mode) {
      enable_developer_mode = false;
    } else {
      enable_developer_mode = true;
    }
    amr_manager->set_developer_mode(enable_developer_mode);

    g_print("%s developer mode\n", enable_developer_mode ? "Enable" : "Disable");
    gchar* msg = g_strdup_printf("%s", enable_developer_mode ? "Enable" : "Disable");
    show_text(devleoper_mode_text_view, msg);
    g_free(msg);
  }
}

static void call_me_completed_api()
{
  if (check_amr_manager()) {
    bool result = amr_manager->me_completed();
    if (result) {
        g_print("me completed success\n");
    } else {
        g_print("me completed failed\n");
    }
    gchar* msg = g_strdup_printf("me completed %s", result ? "success" : "failed");
    show_text(me_completed_text_view, msg);
    g_free(msg);
  }
}

static void demo_p2p_cmd_status_changed(Command cmd, CmdStatus result)
{
  if(cmd != Command::P2PNav) {
    printf("cmd is not p2p\n");
    return;
  }

  if(result != CmdStatus::SUCCEEDED) {
    printf("execute p2p cmd failed\n");
    p2p_return_val = false;
    g_mutex_lock(mutex_);
    g_cond_signal(cond_);
    g_mutex_unlock(mutex_);
    return;
  }

  gchar* msg = g_strdup_printf("arrive target position");
  async_show_text(charging_text_view, msg);
  g_free(msg);

  sleep(2);

  g_mutex_lock(mutex_);
  g_cond_signal(cond_);
  g_mutex_unlock(mutex_);
  p2p_return_val = true;
  printf("execute p2p cmd success\n");
}

static bool p2p(double* goal)
{
  CmdStatus result = amr_manager->send_cmd(Command::P2PNav, goal, 3);
  if (result !=  CmdStatus::SUCCEEDED) {
    printf("send p2p failed\n");
    return false;
  }
  g_mutex_lock(mutex_);
  g_cond_wait(cond_, mutex_);
  g_mutex_unlock(mutex_);

  if (!p2p_return_val) {
    return false;
  }
  printf("execute next p2p\n");
  return true;
}

static void* demo(void*)
{
  if (check_input_text()) {
    double goals[200] = {0.0};
    int len = get_goal(goals);
    amr_manager->register_command_status_cb(demo_p2p_cmd_status_changed);

    int cycle_count = 0;
    show_demo = true;
    while(show_demo) {
      int count = 0;
      cycle_count++;
      for (int i = 0; i < len; i += 3) {
        double goal[3];
        goal[0] = goals[i + 0];
        goal[1] = goals[i + 1];
        goal[2] = goals[i + 2];
        count++;
        g_print("going to point%d(%.2f,%.2f,%.2f) of cycle %d\n",
            count, goal[0], goal[1], goal[2], cycle_count);
        gchar* msg = g_strdup_printf("going to point%d(%.2f,%.2f,%.2f) of cycle %d",
          count, goal[0], goal[1], goal[2], cycle_count);
        async_show_text(charging_text_view, msg);
        g_free(msg);
        bool result = p2p(goal);
        if(!result) {
          g_print("go to state point%d(%.2f,%.2f,%.2f)of cycle %d failed\n",
            count, goal[0], goal[1], goal[2], cycle_count);
          gchar* msg2 = g_strdup_printf("go to state point%d(%.2f,%.2f,%.2f)of cycle %d failed",
            count, goal[0], goal[1], goal[2], cycle_count);
          async_show_text(charging_text_view, msg2);
          g_free(msg2);
          show_demo = false;
          break;
        }
        if (!show_demo) {
          break;
        }
      }
      g_print("cycle_count = %d, show_demo= %d\n",cycle_count, show_demo);
    }
  }
}

static void call_demo_api()
{
  if (check_amr_manager()) {
    g_thread_new("demo", demo, nullptr);
    g_print("showing demo\n");
    gchar* msg = g_strdup_printf("showing demo");
    show_text(charging_text_view, msg);
    g_free(msg);
  }
}

static bool charging()
{
  //mcb will charge on developer mode even if power is normal
  amr_manager->set_developer_mode(true);
  //charging state is origin point
  double goal[3] = {0.0,0.0,0.0};
  CmdStatus result = amr_manager->send_cmd(Command::P2PNav, goal, 3);
  if (result ==  CmdStatus::SUCCEEDED) {
    return true;
  } else {
    return false;
  }
}

static void call_finish_demo_api()
{
    show_demo = false;
    g_print("finish demo\n");
    gchar* msg = g_strdup_printf("finish demo");
    show_text(finish_demo_text_view, msg);
    g_free(msg);
}

static void call_charging_api()
{
  if (check_amr_manager()) {
    bool result = charging();
    if (result) {
        g_print("charging success\n");
    } else {
        g_print("charging failed\n");
    }
    gchar* msg = g_strdup_printf("charging %s", result ? "success" : "failed");
    show_text(charging_text_view, msg);
    g_free(msg);
  }
}

static void call_send_me_cmd_api()
{
  if (check_amr_manager()) {
    Command cmd = Command::ME;
    CmdStatus result = amr_manager->send_cmd(cmd, NULL, 0);
    if (result ==  CmdStatus::SUCCEEDED) {
        g_print("Send me cmd success\n");
    } else {
        g_print("Send me cmd failed\n");
    }
    gchar* msg = g_strdup_printf("Send me cmd %s",
        (result ==  CmdStatus::SUCCEEDED) ? "success" : "failed");
    show_text(send_me_cmd_text_view, msg);
    g_free(msg);
  }
}

static void call_send_ae_cmd_api()
{
  if (check_amr_manager()) {
    Command cmd = Command::AE;
    CmdStatus result = amr_manager->send_cmd(cmd, NULL, 0);
    if (result ==  CmdStatus::SUCCEEDED) {
        g_print("Send ae cmd success\n");
    } else {
        g_print("Send ae cmd failed\n");
    }
    gchar* msg = g_strdup_printf("Send ae cmd %s",
        (result ==  CmdStatus::SUCCEEDED) ? "success" : "failed");
    show_text(send_ae_cmd_text_view, msg);
    g_free(msg);
  }
}

static void call_send_p2p_cmd_api()
{
  if (check_amr_manager() && check_input_text()) {
    double goal[100] = {0.0};
    Command cmd = Command::P2PNav;
    int len = get_goal(goal);
    CmdStatus result = amr_manager->send_cmd(cmd, goal, len);
    if (result ==  CmdStatus::SUCCEEDED) {
        g_print("Send p2p cmd success\n");
    } else {
        g_print("Send p2p cmd failed\n");
    }
    gchar* msg = g_strdup_printf("Send p2p cmd %s",
        (result ==  CmdStatus::SUCCEEDED) ? "success" : "failed");
    show_text(send_p2p_cmd_text_view, msg);
    g_free(msg);
  }
}

static void call_send_follow_path_cmd_api()
{
  if (check_amr_manager()) {
    double goal[3000] = {0.0};
    Command cmd = Command::FollowPath;
    int len = get_goal(goal);
    CmdStatus result = amr_manager->send_cmd(cmd, goal, len);
    if (result ==  CmdStatus::SUCCEEDED) {
      g_print("Send follow path cmd success\n");
    } else {
      g_print("Send follow path cmd failed\n");
    }
    gchar* msg = g_strdup_printf("Send follow path cmd %s",
        (result ==  CmdStatus::SUCCEEDED) ? "success" : "failed");
    show_text(send_follow_path_cmd_text_view, msg);
    g_free(msg);
  }
}

static void call_send_cancel_subcmd_api()
{
  if (check_amr_manager()) {
    SubCommand cmd = SubCommand::Cancel;
    CmdStatus result = amr_manager->send_subcmd(cmd);
    if (result ==  CmdStatus::SUCCEEDED) {
        g_print("Send cancel subcmd success\n");
    } else {
        g_print("Send cancel subcmd failed\n");
    }
    gchar* msg = g_strdup_printf("Send cancel subcmd %s",
        (result ==  CmdStatus::SUCCEEDED) ? "success" : "failed");
    show_text(send_cancel_subcmd_text_view, msg);
    g_free(msg);
  }
}

static void call_send_pause_subcmd_api()
{
  if (check_amr_manager()) {
    SubCommand cmd = SubCommand::Pause;
    CmdStatus result = amr_manager->send_subcmd(cmd);
    if (result ==  CmdStatus::SUCCEEDED) {
        g_print("Send pause subcmd success\n");
    } else {
        g_print("Send pause subcmd failed\n");
    }
    gchar* msg = g_strdup_printf("Send pause subcmd %s",
        (result ==  CmdStatus::SUCCEEDED) ? "success" : "failed");
    show_text(send_pause_subcmd_text_view, msg);
    g_free(msg);
  }
}

static void call_send_resume_subcmd_api()
{
  if (check_amr_manager()) {
    SubCommand cmd = SubCommand::Resume;
    CmdStatus result = amr_manager->send_subcmd(cmd);
    if (result ==  CmdStatus::SUCCEEDED) {
        g_print("Send resume subcmd success\n");
    } else {
        g_print("Send resume subcmd failed\n");
    }
    gchar* msg = g_strdup_printf("Send resume subcmd %s",
        (result ==  CmdStatus::SUCCEEDED) ? "success" : "failed");
    show_text(send_resume_subcmd_text_view, msg);
    g_free(msg);
  }
}

static void call_add_marked_narrow_area_api()
{
  if (check_amr_manager()) {
    narrow_area area;
    get_narrow_area(area);
    narrow_area* area_ptr = &area;
    uint8_t result = amr_manager->add_marked_narrow_area(area_ptr);
    if (result > 0) {
        g_print("Add marked narrow area success\n");
    } else {
        g_print("Add marked narrow area failed\n");
    }
    gchar* msg = g_strdup_printf("Add narrow area(%d) %s",
        result, (result > 0) ? "success" : "failed");
    show_text(add_marked_narrow_area_text_view, msg);
    g_free(msg);
  }
}

static void call_add_marked_point_api()
{
  if (check_amr_manager()) {
    amr_pose point1;
    amr_pose point2;
    narrow_area area;
    if (get_input_text_separator_count() == 5) {
      get_points(point1, point2);
      generate_narrow_area(point1, point2, area);

      narrow_area* area_ptr = &area;
      uint8_t res = amr_manager->add_marked_narrow_area(area_ptr);
      if (res > 0) {
        g_print("Add narrow area success\n");
        amr_pose* point_ptr = &point1;
        res = amr_manager->add_marked_point(point_ptr);
      }
      if (res > 0) {
        g_print("Add marked point1 success\n");
        amr_pose* point_ptr = &point2;
        res = amr_manager->add_marked_point(point_ptr);
      }
      if (res > 0) {
        g_print("Add narrow info success\n");
      } else {
        g_print("Add narrow info failed\n");
      }
      gchar* msg = g_strdup_printf("Add marked points & narrow info(%d) %s",
          res, (res > 0) ? "success" : "failed");
      show_text(add_marked_point_text_view, msg);
      g_free(msg);
    } else if (get_input_text_separator_count() == 2) {
      get_point(point1);
      amr_pose* point_ptr = &point1;
      uint8_t result = amr_manager->add_marked_point(point_ptr);
      if (result > 0) {
        g_print("Add marked point info success\n");
      } else {
        g_print("Add marked point info failed\n");
      }
      gchar* msg = g_strdup_printf("Add narrow info(%d) %s",
          result, (result > 0) ? "success" : "failed");
      show_text(add_marked_point_text_view, msg);
      g_free(msg);
    }
  }
}

static void call_get_marked_narrow_area_list_api()
{
  if (check_amr_manager()) {
    narrow_area list[255];
    uint32_t len = amr_manager->get_marked_narrow_area_list(&list[0]);
    if (len > 0) {
      g_print("Get marked narrow area list success\n");
    } else {
      g_print("Get marked narrow area list failed\n");
    }

    gchar* msg = get_marked_narrow_area_list(&list[0], len);
    show_text(get_marked_narrow_area_list_text_view, msg);
    g_free(msg);
  }
}

static void call_get_marked_point_list_api()
{
  if (check_amr_manager()) {
    uint32_t id = get_narrow_area_id();
    amr_pose list[2];
    bool result = amr_manager->get_marked_point_list(id, &list[0]);
    if (result) {
      g_print("Get marked point list success\n");
    } else {
      g_print("Get marked point list failed\n");
    }

    gchar* msg = get_marked_point_list(&list[0]);
    show_text(get_marked_point_list_text_view, msg);
    g_free(msg);
  }
}

static void call_delete_marked_narrow_area_api()
{
  if (check_amr_manager()) {
    uint32_t id = get_narrow_area_id();
    bool result = amr_manager->delete_marked_narrow_area(id);
    if (result) {
      g_print("Delete marked narrow area success\n");
    } else {
      g_print("Delete marked narrow area failed\n");
    }
    gchar* msg = g_strdup_printf("Delete marked narrow area %s",
        result ? "success" : "failed");
    show_text(delete_marked_narrow_area_text_view, msg);
    g_free(msg);
  }
}

static void call_delete_marked_point_api()
{
  if (check_amr_manager()) {
    amr_pose point;
    get_point(point);
    bool result = amr_manager->delete_marked_point(point);
    if (result) {
      g_print("Delete marked point success\n");
    } else {
      g_print("Delete marked point failed\n");
    }
    gchar* msg = g_strdup_printf("Delete marked point %s",
        result ? "success" : "failed");
    show_text(delete_marked_point_text_view, msg);
    g_free(msg);
  }
}

static void call_change_mode_api()
{
  if (check_amr_manager()) {
    //0: speed mode, 1: position mode
    uint8_t mode = get_mode();
    bool result = amr_manager->change_mode(mode);
    if (result) {
      g_print("Change mode %d success\n", mode);
    } else {
      g_print("Change mode %d failed\n", mode);
    }
    gchar* msg = g_strdup_printf("Change mode %d %s",
        mode, result ? "success" : "failed");
    show_text(change_mode_text_view, msg);
    g_free(msg);
  }
}

static void call_check_anchor_point_api()
{
  if (check_amr_manager()) {
    gchar* msg = g_strdup_printf("Checking anchor point...\n");
    show_text(check_anchor_point_text_view, msg);
    bool result = amr_manager->check_anchor_point();
    if (result) {
      g_print("Check anchor point success\n");
    } else {
      g_print("Check anchor point failed\n");
    }
    msg = g_strdup_printf("Check anchor point %s",
         result ? "success" : "failed");
    show_text(check_anchor_point_text_view, msg);
    g_free(msg);
  }
}

static void call_add_waypoint_api()
{
  if (check_amr_manager()) {
    amr_pose pose;
    if (check_input_text()) {
      get_point(pose);
    } else {
      bool result = amr_manager->get_amr_pose(pose);
      if (result) {
        g_print("Get amr pose success\n");
      } else {
        g_print("Get amr pose failed\n");
        return;
      }
    }
    if (waypoint_count > 254) {
      g_print("Add waypoint failed, count=%d\n", waypoint_count);
      return;
    }
    follow_path[waypoint_count].x = pose.x;
    follow_path[waypoint_count].y = pose.y;
    follow_path[waypoint_count].angle = pose.angle;
    waypoint_count++;
    g_print("Add waypoint success, count=%d\n", waypoint_count);
    gchar* msg = g_strdup_printf("%d", waypoint_count);
    show_text(waypoint_count_text_view, msg);
    g_free(msg);
  }
}

static void call_remove_waypoint_api()
{
  if (check_amr_manager()) {
    if (waypoint_count == 0) {
      g_print("Remove waypoint failed, count=%d\n", waypoint_count);
      return;
    }
    waypoint_count--;
    follow_path[waypoint_count].x = 0;
    follow_path[waypoint_count].y = 0;
    follow_path[waypoint_count].angle = 0;
    g_print("Remove waypoint success, count=%d\n", waypoint_count);
    gchar* msg = g_strdup_printf("%d", waypoint_count);
    show_text(waypoint_count_text_view, msg);
    g_free(msg);
  }
}

static void call_generate_follow_path_api()
{
  if (check_amr_manager()) {
    if (waypoint_count == 0) {
      g_print("Generate follow path failed due to no waypoints\n");
      return;
    }
    double path[3000] = {0.0};
    uint32_t len = get_follow_path(path);

    uint32_t index = amr_manager->generate_follow_path(path, len);
    if (index > 0) {
      g_print("Generate follow path success\n");
    } else {
      g_print("Generate follow path failed\n");
    }
    gchar* msg = g_strdup_printf("Generate follow path(%d) %s",
         index, (index > 0) ? "success" : "failed");
    show_text(generate_follow_path_text_view, msg);
    g_free(msg);
  }
}

static void call_remove_follow_path_api()
{
  if (check_amr_manager()) {
    uint32_t id = get_follow_path_id();
    bool result = amr_manager->remove_follow_path(id);
    if (result) {
      g_print("Remove follow path success\n");
    } else {
      g_print("Remove follow path failed\n");
    }
    gchar* msg = g_strdup_printf("Remove follow path %s",
        result ? "success" : "failed");
    show_text(remove_follow_path_text_view, msg);
    g_free(msg);
  }
}

static void call_adjust_angle_api()
{
  if (check_amr_manager()) {
    double angle = get_angle_or_linear_odom();
    bool result = amr_manager->adjust_angle(angle);
    if (result) {
      g_print("Adjust angle success\n");
    } else {
      g_print("Adjust angle failed\n");
    }
    gchar* msg = g_strdup_printf("Adjust angle %s",
        result ? "success" : "failed");
    show_text(adjust_angle_text_view, msg);
    g_free(msg);
  }
}

static void call_adjust_linear_odom_api()
{
  if (check_amr_manager()) {
    double odom = get_angle_or_linear_odom();
    bool result = amr_manager->adjust_linear_odom(odom);
    if (result) {
      g_print("Adjust linear odom success\n");
    } else {
      g_print("Adjust linear odom failed\n");
    }
    gchar* msg = g_strdup_printf("Adjust linear odom %s",
        result ? "success" : "failed");
    show_text(adjust_linear_odom_text_view, msg);
    g_free(msg);
  }
}

//Button
static GtkWidget* add_button(GtkWidget* fixed, gchar* label, int x, int y)
{
  GtkWidget* button = gtk_button_new_with_label(label);
  gtk_fixed_put(GTK_FIXED(fixed), button, x, y);
  return button;
}

static void add_all_button(GtkWidget *fixed)
{
  GtkWidget* button;
  //col one
  button = add_button(fixed, (gchar*)"init_amr",
    BUTTON_START_X, BUTTON_START_Y);
  g_signal_connect(button, "clicked", G_CALLBACK(call_init_amr_api), NULL);

  button = add_button(fixed, (gchar*)"release_amr",
   BUTTON_START_X, BUTTON_START_Y + BUTTON_INTERVAL_Y * 1);
  g_signal_connect(button, "clicked", G_CALLBACK(call_release_amr_api), NULL);

  button = add_button(fixed, (gchar*)"get_map",
   BUTTON_START_X, BUTTON_START_Y + BUTTON_INTERVAL_Y * 2);
  g_signal_connect(button, "clicked", G_CALLBACK(call_get_map_api), NULL);

  button = add_button(fixed, (gchar*)"get_amr_pose",
   BUTTON_START_X, BUTTON_START_Y + BUTTON_INTERVAL_Y * 3);
  g_signal_connect(button, "clicked", G_CALLBACK(call_get_amr_pose_api), NULL);

  button = add_button(fixed, (gchar*)"get_amr_status",
   BUTTON_START_X, BUTTON_START_Y + BUTTON_INTERVAL_Y * 4);
  g_signal_connect(button, "clicked", G_CALLBACK(call_get_amr_status_api), NULL);

  button = add_button(fixed, (gchar*)"register_motion_cb",
   BUTTON_START_X, BUTTON_START_Y + BUTTON_INTERVAL_Y * 5);
  g_signal_connect(button, "clicked", G_CALLBACK(call_register_amr_motion_path_cb_api), NULL);

  button = add_button(fixed, (gchar*)"register_cmd_cb",
   BUTTON_START_X, BUTTON_START_Y + BUTTON_INTERVAL_Y * 6);
  g_signal_connect(button, "clicked", G_CALLBACK(call_register_command_status_cb_api), NULL);

  button = add_button(fixed, (gchar*)"register_amr_status_cb",
   BUTTON_START_X, BUTTON_START_Y + BUTTON_INTERVAL_Y * 7);
  g_signal_connect(button, "clicked", G_CALLBACK(call_register_amr_status_cb_api), NULL);

  button = add_button(fixed, (gchar*)"enable_developer_mode",
   BUTTON_START_X, BUTTON_START_Y + BUTTON_INTERVAL_Y * 8);
  g_signal_connect(button, "clicked", G_CALLBACK(call_enable_developer_mode_api), NULL);

  button = add_button(fixed, (gchar*)"me_completed",
    BUTTON_START_X, BUTTON_START_Y + BUTTON_INTERVAL_Y * 9);
  g_signal_connect(button, "clicked", G_CALLBACK(call_me_completed_api), NULL);

  button = add_button(fixed, (gchar*)"demo",
    BUTTON_START_X, BUTTON_START_Y + BUTTON_INTERVAL_Y * 10);
  g_signal_connect(button, "clicked", G_CALLBACK(call_demo_api), NULL);

  button = add_button(fixed, (gchar*)"charging",
    BUTTON_START_X, BUTTON_START_Y + BUTTON_INTERVAL_Y * 11);
  g_signal_connect(button, "clicked", G_CALLBACK(call_charging_api), NULL);

  button = add_button(fixed, (gchar*)"finish_demo",
    BUTTON_START_X, BUTTON_START_Y + BUTTON_INTERVAL_Y * 12);
  g_signal_connect(button, "clicked", G_CALLBACK(call_finish_demo_api), NULL);

  button = add_button(fixed, (gchar*)"change_mode",
    BUTTON_START_X, BUTTON_START_Y + BUTTON_INTERVAL_Y * 13);
  g_signal_connect(button, "clicked", G_CALLBACK(call_change_mode_api), NULL);

  button = add_button(fixed, (gchar*)"check_anchor_point",
    BUTTON_START_X, BUTTON_START_Y + BUTTON_INTERVAL_Y * 14);
  g_signal_connect(button, "clicked", G_CALLBACK(call_check_anchor_point_api), NULL);

  button = add_button(fixed, (gchar*)"add_waypoint",
    BUTTON_START_X, BUTTON_START_Y + BUTTON_INTERVAL_Y * 15);
  g_signal_connect(button, "clicked", G_CALLBACK(call_add_waypoint_api), NULL);

  button = add_button(fixed, (gchar*)"remove_waypoint",
    BUTTON_START_X, BUTTON_START_Y + BUTTON_INTERVAL_Y * 16);
  g_signal_connect(button, "clicked", G_CALLBACK(call_remove_waypoint_api), NULL);

  button = add_button(fixed, (gchar*)"generate_follow_path",
    BUTTON_START_X + 200, BUTTON_START_Y + BUTTON_INTERVAL_Y * 16);
  g_signal_connect(button, "clicked", G_CALLBACK(call_generate_follow_path_api), NULL);

  button = add_button(fixed, (gchar*)"remove_follow_path",
    BUTTON_START_X, BUTTON_START_Y + BUTTON_INTERVAL_Y * 17);
  g_signal_connect(button, "clicked", G_CALLBACK(call_remove_follow_path_api), NULL);

  ////col two
  button = add_button(fixed, (gchar*)"send_me_cmd",
    BUTTON_START_X + BUTTON_INTERVAL_X, BUTTON_START_Y);
  g_signal_connect(button, "clicked", G_CALLBACK(call_send_me_cmd_api), NULL);

  button = add_button(fixed, (gchar*)"send_ae_cmd",
    BUTTON_START_X + BUTTON_INTERVAL_X, BUTTON_START_Y + BUTTON_INTERVAL_Y);
  g_signal_connect(button, "clicked", G_CALLBACK(call_send_ae_cmd_api), NULL);

  button = add_button(fixed, (gchar*)"send_p2p_cmd",
   BUTTON_START_X + BUTTON_INTERVAL_X, BUTTON_START_Y + BUTTON_INTERVAL_Y * 2);
  g_signal_connect(button, "clicked", G_CALLBACK(call_send_p2p_cmd_api), NULL);

  button = add_button(fixed, (gchar*)"send_follow_path_cmd",
    BUTTON_START_X + BUTTON_INTERVAL_X, BUTTON_START_Y + BUTTON_INTERVAL_Y * 3);
  g_signal_connect(button, "clicked", G_CALLBACK(call_send_follow_path_cmd_api), NULL);

  button = add_button(fixed, (gchar*)"send_cancel_subcmd",
    BUTTON_START_X + BUTTON_INTERVAL_X, BUTTON_START_Y + BUTTON_INTERVAL_Y * 4);
  g_signal_connect(button, "clicked", G_CALLBACK(call_send_cancel_subcmd_api), NULL);

  button = add_button(fixed, (gchar*)"send_pause_subcmd",
   BUTTON_START_X + BUTTON_INTERVAL_X, BUTTON_START_Y + BUTTON_INTERVAL_Y * 5);
  g_signal_connect(button, "clicked", G_CALLBACK(call_send_pause_subcmd_api), NULL);

  button = add_button(fixed, (gchar*)"send_resume_subcmd",
    BUTTON_START_X + BUTTON_INTERVAL_X, BUTTON_START_Y + BUTTON_INTERVAL_Y * 6);
  g_signal_connect(button, "clicked", G_CALLBACK(call_send_resume_subcmd_api), NULL);

  button = add_button(fixed, (gchar*)"add_narrow_area",
    BUTTON_START_X + BUTTON_INTERVAL_X, BUTTON_START_Y + BUTTON_INTERVAL_Y * 7);
  g_signal_connect(button, "clicked", G_CALLBACK(call_add_marked_narrow_area_api), NULL);

  button = add_button(fixed, (gchar*)"add_marked_point",
    BUTTON_START_X + BUTTON_INTERVAL_X, BUTTON_START_Y + BUTTON_INTERVAL_Y * 8);
  g_signal_connect(button, "clicked", G_CALLBACK(call_add_marked_point_api), NULL);

  button = add_button(fixed, (gchar*)"get_narrow_area",
    BUTTON_START_X + BUTTON_INTERVAL_X, BUTTON_START_Y + BUTTON_INTERVAL_Y * 9);
  g_signal_connect(button, "clicked", G_CALLBACK(call_get_marked_narrow_area_list_api), NULL);

  button = add_button(fixed, (gchar*)"get_marked_point",
    BUTTON_START_X + BUTTON_INTERVAL_X, BUTTON_START_Y + BUTTON_INTERVAL_Y * 10);
  g_signal_connect(button, "clicked", G_CALLBACK(call_get_marked_point_list_api), NULL);

  button = add_button(fixed, (gchar*)"delete_narrow_area",
    BUTTON_START_X + BUTTON_INTERVAL_X, BUTTON_START_Y + BUTTON_INTERVAL_Y * 11);
  g_signal_connect(button, "clicked", G_CALLBACK(call_delete_marked_narrow_area_api), NULL);

  button = add_button(fixed, (gchar*)"delete_marked_point",
    BUTTON_START_X + BUTTON_INTERVAL_X, BUTTON_START_Y + BUTTON_INTERVAL_Y * 12);
  g_signal_connect(button, "clicked", G_CALLBACK(call_delete_marked_point_api), NULL);

  button = add_button(fixed, (gchar*)"adjust_angle",
    BUTTON_START_X + BUTTON_INTERVAL_X, BUTTON_START_Y + BUTTON_INTERVAL_Y * 13);
  g_signal_connect(button, "clicked", G_CALLBACK(call_adjust_angle_api), NULL);

  button = add_button(fixed, (gchar*)"adjust_linear_odom",
    BUTTON_START_X + BUTTON_INTERVAL_X, BUTTON_START_Y + BUTTON_INTERVAL_Y * 14);
  g_signal_connect(button, "clicked", G_CALLBACK(call_adjust_linear_odom_api), NULL);
}

//TextView
static GtkTextBuffer* add_text_view(GtkWidget* fixed, int x, int y)
{
  GtkWidget* view = gtk_text_view_new();
  GtkTextBuffer* buffer = gtk_text_view_get_buffer(GTK_TEXT_VIEW(view));
  gtk_fixed_put(GTK_FIXED(fixed), view, x, y);
  return buffer;
}

static void add_all_text_view(GtkWidget *fixed)
{
  //col one
  init_amr_text_view = add_text_view(
    fixed, BUTTON_START_X + 150, BUTTON_START_Y + 10);
  release_amr_text_view = add_text_view(
    fixed, BUTTON_START_X + 150, BUTTON_START_Y + BUTTON_INTERVAL_Y * 1 + 10);
  map_text_view = add_text_view(
    fixed, BUTTON_START_X + 150, BUTTON_START_Y + BUTTON_INTERVAL_Y * 2 + 10);
  amr_pose_text_view = add_text_view(
    fixed, BUTTON_START_X + 150, BUTTON_START_Y + BUTTON_INTERVAL_Y * 3 + 10);
  amr_status_text_view = add_text_view(
    fixed, BUTTON_START_X + 160, BUTTON_START_Y + BUTTON_INTERVAL_Y * 4 + 10);
  motion_path_cb_text_view = add_text_view(
    fixed, BUTTON_START_X + 170, BUTTON_START_Y + BUTTON_INTERVAL_Y * 5 + 10);
  command_status_cb_text_view = add_text_view(
    fixed, BUTTON_START_X + 150, BUTTON_START_Y + BUTTON_INTERVAL_Y * 6 + 10);
  amr_status_cb_text_view = add_text_view(
    fixed, BUTTON_START_X + 200, BUTTON_START_Y + BUTTON_INTERVAL_Y * 7 + 10);
  devleoper_mode_text_view = add_text_view(
    fixed, BUTTON_START_X + 210, BUTTON_START_Y + BUTTON_INTERVAL_Y * 8 + 10);
  me_completed_text_view = add_text_view(
    fixed, BUTTON_START_X + 150, BUTTON_START_Y + BUTTON_INTERVAL_Y * 9 + 10);
  charging_text_view = add_text_view(
    fixed, BUTTON_START_X + 100, BUTTON_START_Y + BUTTON_INTERVAL_Y * 11 + 10);
  finish_demo_text_view = add_text_view(
    fixed, BUTTON_START_X + 150, BUTTON_START_Y + BUTTON_INTERVAL_Y * 12 + 10);
  change_mode_text_view = add_text_view(
    fixed, BUTTON_START_X + 150, BUTTON_START_Y + BUTTON_INTERVAL_Y * 13 + 10);
  check_anchor_point_text_view = add_text_view(
    fixed, BUTTON_START_X + 200, BUTTON_START_Y + BUTTON_INTERVAL_Y * 14 + 10);
  waypoint_count_text_view = add_text_view(
    fixed, BUTTON_START_X + 350, BUTTON_START_Y + BUTTON_INTERVAL_Y * 15 + 10);
  generate_follow_path_text_view = add_text_view(
    fixed, BUTTON_START_X + 300, BUTTON_START_Y + BUTTON_INTERVAL_Y * 17 + 10);
  remove_follow_path_text_view = add_text_view(
    fixed, BUTTON_START_X + 300, BUTTON_START_Y + BUTTON_INTERVAL_Y * 17 + 10);

  //col two
  send_me_cmd_text_view = add_text_view(
    fixed, BUTTON_START_X + BUTTON_INTERVAL_X + 150, BUTTON_START_Y + 10);
  send_ae_cmd_text_view = add_text_view(
    fixed, BUTTON_START_X + BUTTON_INTERVAL_X + 150, BUTTON_START_Y + BUTTON_INTERVAL_Y * 1 + 10);
  send_p2p_cmd_text_view = add_text_view(
    fixed, BUTTON_START_X + BUTTON_INTERVAL_X + 350, BUTTON_START_Y + BUTTON_INTERVAL_Y * 2 + 10);
  send_follow_path_cmd_text_view = add_text_view(
    fixed, BUTTON_START_X + BUTTON_INTERVAL_X + 400, BUTTON_START_Y + BUTTON_INTERVAL_Y * 3 + 10);
  send_cancel_subcmd_text_view = add_text_view(
    fixed, BUTTON_START_X + BUTTON_INTERVAL_X + 200, BUTTON_START_Y + BUTTON_INTERVAL_Y * 4 + 10);
  send_pause_subcmd_text_view = add_text_view(
    fixed, BUTTON_START_X + BUTTON_INTERVAL_X + 200, BUTTON_START_Y + BUTTON_INTERVAL_Y * 5 + 10);
  send_resume_subcmd_text_view = add_text_view(
    fixed, BUTTON_START_X + BUTTON_INTERVAL_X + 200, BUTTON_START_Y + BUTTON_INTERVAL_Y * 6 + 10);
  add_marked_narrow_area_text_view = add_text_view(
    fixed, BUTTON_START_X + BUTTON_INTERVAL_X + 400, BUTTON_START_Y + BUTTON_INTERVAL_Y * 7 + 10);
  add_marked_point_text_view = add_text_view(
    fixed, BUTTON_START_X + BUTTON_INTERVAL_X + 400, BUTTON_START_Y + BUTTON_INTERVAL_Y * 8 + 10);
  get_marked_narrow_area_list_text_view = add_text_view(
    fixed, BUTTON_START_X + BUTTON_INTERVAL_X + 200, BUTTON_START_Y + BUTTON_INTERVAL_Y * 9 + 10);
  get_marked_point_list_text_view = add_text_view(
    fixed, BUTTON_START_X + BUTTON_INTERVAL_X + 400, BUTTON_START_Y + BUTTON_INTERVAL_Y * 10 + 10);
  delete_marked_narrow_area_text_view = add_text_view(
    fixed, BUTTON_START_X + BUTTON_INTERVAL_X + 400, BUTTON_START_Y + BUTTON_INTERVAL_Y * 11 + 10);
  delete_marked_point_text_view = add_text_view(
    fixed, BUTTON_START_X + BUTTON_INTERVAL_X + 400, BUTTON_START_Y + BUTTON_INTERVAL_Y * 12 + 10);
  adjust_angle_text_view = add_text_view(
    fixed, BUTTON_START_X + BUTTON_INTERVAL_X + 400, BUTTON_START_Y + BUTTON_INTERVAL_Y * 13 + 10);
  adjust_linear_odom_text_view = add_text_view(
    fixed, BUTTON_START_X + BUTTON_INTERVAL_X + 400, BUTTON_START_Y + BUTTON_INTERVAL_Y * 14 + 10);
}

//Edit
static void p2p_input_callback(GtkWidget *widget, gpointer input)
{
  g_print("Receive p2p input\n");
  const gchar* text;
  text = gtk_entry_get_text(GTK_ENTRY(input));
  memset(input_text, 0 , INPUT_TEXT_SIZE);
  g_strlcpy(input_text, text, INPUT_TEXT_SIZE);
  printf("p2p:%s\n", input_text);
}

static void follow_path_input_callback(GtkWidget *widget, gpointer input)
{
  g_print("Receive follow path input\n");
  const gchar* text;
  text = gtk_entry_get_text(GTK_ENTRY(input));
  memset(input_text, 0 , INPUT_TEXT_SIZE);
  g_strlcpy(input_text, text, INPUT_TEXT_SIZE);
  printf("follow path:%s\n", input_text);
}

static void add_narrow_area_input_callback(GtkWidget *widget, gpointer input)
{
  g_print("Receive narrow area\n");
  const gchar* text;
  text = gtk_entry_get_text(GTK_ENTRY(input));
  memset(input_text, 0 , INPUT_TEXT_SIZE);
  g_strlcpy(input_text, text, INPUT_TEXT_SIZE);
  printf("add narrow area:%s\n", input_text);
}

static void add_marked_point_input_callback(GtkWidget *widget, gpointer input)
{
  g_print("Receive narrow area\n");
  const gchar* text;
  text = gtk_entry_get_text(GTK_ENTRY(input));
  memset(input_text, 0 , INPUT_TEXT_SIZE);
  g_strlcpy(input_text, text, INPUT_TEXT_SIZE);
  printf("add narrow area:%s\n", input_text);
}

static void get_narrow_area_id_input_callback(GtkWidget *widget, gpointer input)
{
  g_print("Get narrow area id\n");
  const gchar* text;
  text = gtk_entry_get_text(GTK_ENTRY(input));
  memset(input_text, 0 , INPUT_TEXT_SIZE);
  g_strlcpy(input_text, text, INPUT_TEXT_SIZE);
  printf("get narrow area id:%s\n", input_text);
}

static void delete_narrow_area_id_input_callback(GtkWidget *widget, gpointer input)
{
  g_print("Delete narrow area id\n");
  const gchar* text;
  text = gtk_entry_get_text(GTK_ENTRY(input));
  memset(input_text, 0 , INPUT_TEXT_SIZE);
  g_strlcpy(input_text, text, INPUT_TEXT_SIZE);
  printf("delete narrow area id:%s\n", input_text);
}

static void delete_point_input_callback(GtkWidget *widget, gpointer input)
{
  g_print("Receive point\n");
  const gchar* text;
  text = gtk_entry_get_text(GTK_ENTRY(input));
  memset(input_text, 0 , INPUT_TEXT_SIZE);
  g_strlcpy(input_text, text, INPUT_TEXT_SIZE);
  printf("point:%s\n", input_text);
}

static void adjust_angle_input_callback(GtkWidget *widget, gpointer input)
{
  g_print("Receive angle\n");
  const gchar* text;
  text = gtk_entry_get_text(GTK_ENTRY(input));
  memset(input_text, 0 , INPUT_TEXT_SIZE);
  g_strlcpy(input_text, text, INPUT_TEXT_SIZE);
  printf("angle:%s\n", input_text);
}

static void adjust_linear_odom_input_callback(GtkWidget *widget, gpointer input)
{
  g_print("Receive linear odom\n");
  const gchar* text;
  text = gtk_entry_get_text(GTK_ENTRY(input));
  memset(input_text, 0 , INPUT_TEXT_SIZE);
  g_strlcpy(input_text, text, INPUT_TEXT_SIZE);
  printf("linear odom:%s\n", input_text);
}

static void demo_input_callback(GtkWidget *widget, gpointer input)
{
  g_print("Receive demo path\n");
  const gchar* text;
  text = gtk_entry_get_text(GTK_ENTRY(input));
  memset(input_text, 0 , INPUT_TEXT_SIZE);
  g_strlcpy(input_text, text, INPUT_TEXT_SIZE);
  printf("demo path:%s\n", input_text);
}

static void change_mode_input_callback(GtkWidget *widget, gpointer input)
{
  g_print("Receive mode\n");
  const gchar* text;
  text = gtk_entry_get_text(GTK_ENTRY(input));
  memset(input_text, 0 , INPUT_TEXT_SIZE);
  g_strlcpy(input_text, text, INPUT_TEXT_SIZE);
  printf("mode:%s\n", input_text);
}

static void remove_follow_path_input_callback(GtkWidget *widget, gpointer input)
{
  g_print("Receive index of follow path\n");
  const gchar* text;
  text = gtk_entry_get_text(GTK_ENTRY(input));
  memset(input_text, 0 , INPUT_TEXT_SIZE);
  g_strlcpy(input_text, text, INPUT_TEXT_SIZE);
  printf("index:%s\n", input_text);
}

static void add_waypoint_input_callback(GtkWidget *widget, gpointer input)
{
  g_print("Add waypoint\n");
  const gchar* text;
  text = gtk_entry_get_text(GTK_ENTRY(input));
  memset(input_text, 0 , INPUT_TEXT_SIZE);
  g_strlcpy(input_text, text, INPUT_TEXT_SIZE);
  printf("waypoint:%s\n", input_text);
}

static GtkWidget* add_edit(GtkWidget* fixed, int x, int y)
{
  GtkWidget* edit = gtk_entry_new();
  //gtk_entry_set_max_length(GTK_ENTRY(edit), 5);
  gtk_fixed_put(GTK_FIXED(fixed), edit, x, y);
  return edit;
}

static void add_all_edit(GtkWidget* fixed)
{
  GtkWidget* edit;

  //col two
  edit = add_edit(
    fixed, BUTTON_START_X + BUTTON_INTERVAL_X + 150, BUTTON_START_Y + BUTTON_INTERVAL_Y * 2);
  g_signal_connect(edit, "activate", G_CALLBACK(p2p_input_callback), edit);

  edit = add_edit(
    fixed, BUTTON_START_X + BUTTON_INTERVAL_X + 210, BUTTON_START_Y + BUTTON_INTERVAL_Y * 3);
  g_signal_connect(edit, "activate", G_CALLBACK(follow_path_input_callback), edit);

  edit = add_edit(
    fixed, BUTTON_START_X + BUTTON_INTERVAL_X + 210, BUTTON_START_Y + BUTTON_INTERVAL_Y * 7);
  g_signal_connect(edit, "activate", G_CALLBACK(add_narrow_area_input_callback), edit);

  edit = add_edit(
    fixed, BUTTON_START_X + BUTTON_INTERVAL_X + 210, BUTTON_START_Y + BUTTON_INTERVAL_Y * 8);
  g_signal_connect(edit, "activate", G_CALLBACK(add_marked_point_input_callback), edit);

  edit = add_edit(
    fixed, BUTTON_START_X + BUTTON_INTERVAL_X + 210, BUTTON_START_Y + BUTTON_INTERVAL_Y * 10);
  g_signal_connect(edit, "activate", G_CALLBACK(get_narrow_area_id_input_callback), edit);

  edit = add_edit(
    fixed, BUTTON_START_X + BUTTON_INTERVAL_X + 210, BUTTON_START_Y + BUTTON_INTERVAL_Y * 11);
  g_signal_connect(edit, "activate", G_CALLBACK(delete_narrow_area_id_input_callback), edit);

  edit = add_edit(
    fixed, BUTTON_START_X + BUTTON_INTERVAL_X + 210, BUTTON_START_Y + BUTTON_INTERVAL_Y * 12);
  g_signal_connect(edit, "activate", G_CALLBACK(delete_point_input_callback), edit);

  edit = add_edit(
    fixed, BUTTON_START_X + BUTTON_INTERVAL_X + 150, BUTTON_START_Y + BUTTON_INTERVAL_Y * 13);
  g_signal_connect(edit, "activate", G_CALLBACK(adjust_angle_input_callback), edit);

  edit = add_edit(
    fixed, BUTTON_START_X + BUTTON_INTERVAL_X + 210, BUTTON_START_Y + BUTTON_INTERVAL_Y * 14);
  g_signal_connect(edit, "activate", G_CALLBACK(adjust_linear_odom_input_callback), edit);

  //col one
  edit = add_edit(
    fixed, BUTTON_START_X + 100, BUTTON_START_Y + BUTTON_INTERVAL_Y * 10);
  g_signal_connect(edit, "activate", G_CALLBACK(demo_input_callback), edit);

  edit = add_edit(
    fixed, BUTTON_START_X + 150, BUTTON_START_Y + BUTTON_INTERVAL_Y * 13);
  g_signal_connect(edit, "activate", G_CALLBACK(change_mode_input_callback), edit);

  edit = add_edit(
    fixed, BUTTON_START_X + 200, BUTTON_START_Y + BUTTON_INTERVAL_Y * 17);
  g_signal_connect(edit, "activate", G_CALLBACK(remove_follow_path_input_callback), edit);

  edit = add_edit(
    fixed, BUTTON_START_X + 150, BUTTON_START_Y + BUTTON_INTERVAL_Y * 15);
  g_signal_connect(edit, "activate", G_CALLBACK(add_waypoint_input_callback), edit);
}

static void activate(GtkApplication *app, gpointer user_data)
{
  GtkWidget *window;

  window = gtk_application_window_new(app);
  gtk_window_set_title(GTK_WINDOW(window), "Test App");
  gtk_window_set_default_size(GTK_WINDOW(window), WINDOW_WIDTH, WINDOW_HEIGHT);

  GtkWidget *fixed = gtk_fixed_new();
  gtk_container_add(GTK_CONTAINER(window), fixed);

  add_all_button(fixed);
  add_all_text_view(fixed);
  add_all_edit(fixed);

  gtk_widget_show_all(window);
  gdk_threads_init();
}

void loadlib()
{
  amr_manager  = AMRManager::get_instance();

  if(amr_manager == NULL) {
    g_print("AMR manager instance is null\n");
    return;
  }
}

int main(int argc, char **argv)
{
  GtkApplication *app;
  int result;

  g_print("Starting\n");
  loadlib();

  app = gtk_application_new("com.qti.test_app", G_APPLICATION_FLAGS_NONE);
  g_signal_connect(app, "activate", G_CALLBACK (activate), NULL);
  result = g_application_run(G_APPLICATION (app), argc, argv);
  g_object_unref(app);

  return result;
}