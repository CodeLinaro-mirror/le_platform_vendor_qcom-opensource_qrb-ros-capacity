/*
 * Changes from Qualcomm Innovation Center are provided under the following license:
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */
 
#include <string.h>
#include <pthread.h>
#include <unistd.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <utility>

#include "amr_daemon/amr_daemon_service.hpp"
#include "rclcpp/clock.hpp"
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>

namespace amr_daemon
{
AMRDaemonService::AMRDaemonService()
{
  std::unique_lock<std::mutex> lk(request_mutex_);
  RCLCPP_INFO(logger_, "create");

  executor_ = std::shared_ptr<rclcpp::executors::MultiThreadedExecutor>(new rclcpp::executors::MultiThreadedExecutor());

  api_service_client_node_ = std::shared_ptr<ApiServiceClientNode>(new ApiServiceClientNode());
  amr_status_subscribe_node_ = std::shared_ptr<AMRStatusSubscriberNode>(new AMRStatusSubscriberNode());
  cmd_action_client_node_ = std::shared_ptr<CmdActionClientNode>(new CmdActionClientNode());
  sub_cmd_service_client_node_ = std::shared_ptr<SubCmdServiceClientNode>(new SubCmdServiceClientNode());
  marking_system_service_client_ = std::shared_ptr<MarkingSystemServiceClient>(new MarkingSystemServiceClient());
  position_mode_service_client_ = std::shared_ptr<PositionModeServiceClient>(new PositionModeServiceClient());
  virtual_path_service_client_ = std::shared_ptr<VirtualPathServiceClient>(new VirtualPathServiceClient());
  arm_service_client_ = std::shared_ptr<ArmServiceClient>(new ArmServiceClient());
  executor_->add_node(api_service_client_node_);
  executor_->add_node(amr_status_subscribe_node_);
  executor_->add_node(cmd_action_client_node_);
  executor_->add_node(sub_cmd_service_client_node_);
  executor_->add_node(marking_system_service_client_);
  executor_->add_node(position_mode_service_client_);
  executor_->add_node(virtual_path_service_client_);
  executor_->add_node(arm_service_client_);

  register_send_cmd_result_cb();
}

AMRDaemonService::~AMRDaemonService()
{
  RCLCPP_INFO(logger_, "destroy");
}

void AMRDaemonService::int_amr(uint64_t request_id)
{
  bool result = api_service_client_node_->init_amr();
  send_api_result(request_id, APIID::InitAMR, result);
}

void AMRDaemonService::release_amr(uint64_t request_id)
{
  bool result = api_service_client_node_->release_amr();
  send_api_result(request_id, APIID::ReleaseAMR, result);
}

void AMRDaemonService::set_developer_mode(bool enable)
{
  api_service_client_node_->set_developer_mode(enable);
  //no return value
}

void AMRDaemonService::me_completed(uint64_t request_id)
{
  bool result = api_service_client_node_->me_completed();
  send_api_result(request_id, APIID::ME_Completed, result);
}

void AMRDaemonService::add_marked_narrow_area(
  uint64_t request_id, narrow_area& area)
{
  int8_t result = marking_system_service_client_->add_marked_narrow_area(area);
  send_marked_info_result(request_id, APIID::AddMarkedNarrowArea, result);
}

void AMRDaemonService::add_marked_point(
  uint64_t request_id, point_2d& point)
{
  int8_t result = marking_system_service_client_->add_marked_point(point);
  send_marked_info_result(request_id, APIID::AddMarkedPoint, result);
}

void AMRDaemonService::get_marked_narrow_area_list(uint64_t request_id)
{
  vector<double> narrow_area;
  bool result = marking_system_service_client_->get_marked_narrow_area_list(narrow_area);
  send_narrow_area_result(request_id, APIID::GetMarkedNarrowAreaList, result, narrow_area);
}

void AMRDaemonService::get_marked_point_list(uint64_t request_id, uint32_t id)
{
  vector<point_2d> points;
  bool result = marking_system_service_client_->get_marked_point_list(id, points);
  send_marked_point_result(request_id, APIID::GetMarkedPointList, result, points);
}

void AMRDaemonService::delete_marked_narrow_area(uint64_t request_id, uint32_t id)
{
  bool result = marking_system_service_client_->delete_marked_narrow_area(id);
  send_api_result(request_id, APIID::DeleteMarkedNarrowArea, result);
}

void AMRDaemonService::delete_marked_point(uint64_t request_id, point_2d& point)
{
  bool result = marking_system_service_client_->delete_marked_point(point);
  send_api_result(request_id, APIID::DeleteMarkedPoint, result);
}

void AMRDaemonService::change_mode(uint64_t request_id, uint8_t mode)
{
  bool result = position_mode_service_client_->change_mode(mode);
  send_api_result(request_id, APIID::ChangeMode, result);
}

void AMRDaemonService::adjust_angle(uint64_t request_id, double angle)
{
  bool result = position_mode_service_client_->adjust_angle(angle);
  send_api_result(request_id, APIID::AdjustAngle, result);
}

void AMRDaemonService::adjust_linear_odom(uint64_t request_id, double odom)
{
  bool result = position_mode_service_client_->adjust_linear_odom(odom);
  send_api_result(request_id, APIID::AdjustLinearOdom, result);
}

void AMRDaemonService::check_anchor_point(uint64_t request_id)
{
  bool result = marking_system_service_client_->check_anchor_point();
  send_api_result(request_id, APIID::CheckAnchorPoint, result);
}

void AMRDaemonService::add_waypoint(uint64_t request_id, point_2d& point)
{
  uint32_t id = virtual_path_service_client_->add_waypoint(point);
  send_api_result(request_id, APIID::AddWaypoint, id);
}

void AMRDaemonService::remove_waypoint(uint64_t request_id, uint32_t id)
{
  bool result = virtual_path_service_client_->remove_waypoint(id);
  send_api_result(request_id, APIID::RemoveWaypoint, result);
}

void AMRDaemonService::get_waypoint_id_list(uint64_t request_id)
{
  vector<uint32_t> list;
  bool result = virtual_path_service_client_->get_waypoint_id_list(list);
  send_id_list_result(request_id, APIID::GetWaypointIDList, result, list);
}

void AMRDaemonService::get_waypoint(uint64_t request_id, uint32_t id)
{
  point_2d point;
  bool result = virtual_path_service_client_->get_waypoint(id, point);
  send_waypoint_result(request_id, APIID::GetWaypoint, result, point);
}

void AMRDaemonService::add_virtual_path(
  uint64_t request_id, uint32_t id, vector<uint32_t>& waypoints)
{
  bool result = virtual_path_service_client_->add_virtual_path(id, waypoints);
  send_api_result(request_id, APIID::AddVirtualPath, result);
}

void AMRDaemonService::remove_virtual_path(
  uint64_t request_id, uint32_t id, vector<uint32_t>& waypoints)
{
  bool result = virtual_path_service_client_->remove_virtual_path(id, waypoints);
  send_api_result(request_id, APIID::RemoveVirtualPath, result);
}

void AMRDaemonService::get_virtual_path(uint64_t request_id, uint32_t id)
{
  vector<uint32_t> adjacent_waypoints;
  bool result = virtual_path_service_client_->get_virtual_path(id, adjacent_waypoints);
  send_virtual_path_result(request_id, APIID::GetVirtualPath, result, adjacent_waypoints);
}

void AMRDaemonService::add_target_waypoint(uint64_t request_id, point_2d& point)
{
  uint32_t id = virtual_path_service_client_->add_target_waypoint(point);
  send_api_result(request_id, APIID::AddTargetWaypoint, id);
}

void AMRDaemonService::record_compensated_position(uint64_t request_id, uint32_t id)
{
  bool result = arm_service_client_->record_compensated_position(id);
  send_api_result(request_id, APIID::RecordCompensatedPosition, result);
}

void AMRDaemonService::remove_compensated_position(uint64_t request_id, uint32_t id)
{
  bool result = arm_service_client_->remove_compensated_position(id);
  send_api_result(request_id, APIID::RemoveCompensatedPosition, result);
}

void AMRDaemonService::get_compensated_position_list(uint64_t request_id)
{
  vector<uint32_t> list;
  bool result = arm_service_client_->get_compensated_position_list(list);
  send_id_list_result(request_id, APIID::GetCompensatedPositionList, result, list);
}

void AMRDaemonService::compensate_position(uint64_t request_id, uint32_t id)
{
  bool result = arm_service_client_->compensate_position(id);
  send_api_result(request_id, APIID::CompensatePosition, result);
}

void AMRDaemonService::get_arm_mode(uint64_t request_id)
{
  uint8_t result = arm_service_client_->get_arm_mode();
  send_api_result(request_id, APIID::GetARMMode, (uint32_t)result);
}

void AMRDaemonService::set_arm_mode(uint64_t request_id, uint8_t mode)
{
  bool result = arm_service_client_->set_arm_mode(mode);
  send_api_result(request_id, APIID::SetARMMode, result);
}

void AMRDaemonService::move_arm_tcp_pose(uint64_t request_id, vector<double>& pose)
{
  bool result = arm_service_client_->move_arm_tcp_pose(pose);
  send_api_result(request_id, APIID::MoveARMTcpPose, result);
}

void AMRDaemonService::get_arm_tcp_pose(uint64_t request_id)
{
  vector<double> pose;
  bool result = arm_service_client_->get_arm_tcp_pose(pose);
  send_arm_pose_result(request_id, APIID::GetARMTcpPose, result, pose);
}

void AMRDaemonService::arm_target_reachable(uint64_t request_id, vector<double>& pose)
{
  bool result = arm_service_client_->arm_target_reachable(pose);
  send_api_result(request_id, APIID::ARMTargetReachable, result);
}

void AMRDaemonService::handle_sub_cmd(uint64_t request_id, uint8_t sub_cmd_id)
{
  bool result = sub_cmd_service_client_node_->handle_sub_cmd(sub_cmd_id);
  send_sub_cmd_result(request_id, APIID::SendSubCmd, result);
}

void AMRDaemonService::handle_command(
  uint64_t request_id, uint8_t cmd_id,
  geometry_msgs::msg::PoseStamped& pose,
  nav_msgs::msg::Path& path)
{
  cmd_action_client_node_->handle_command(request_id, cmd_id, pose, path);
  // return result by cmd_status_completed_callback_
}

void AMRDaemonService::get_amr_map(uint64_t request_id)
{
  const nav_msgs::msg::OccupancyGrid * map = amr_status_subscribe_node_->get_map();
  send_amr_map(request_id, *map);
}

void AMRDaemonService::get_amr_pose(uint64_t request_id)
{
  geometry_msgs::msg::PoseStamped pose;
  amr_status_subscribe_node_->get_amr_pose(pose);
  send_amr_pose(request_id, (uint8_t)APIID::GetAMRPose, pose);
}

void AMRDaemonService::get_amr_status_info(uint64_t request_id)
{
  amr_interfaces::msg::AMRStatus * msg = amr_status_subscribe_node_->get_status_info();
  send_amr_status_info(request_id, *msg);
}

void AMRDaemonService::register_amr_status_cb()
{
  amr_status_changed_callback_ = [&](const amr_interfaces::msg::AMRStatus& info) {
    //for amr status or amr pose callback, set rquest id to 0
    //because there is no request for these
    send_status_info(0, (uint8_t)APIID::RegisterAMRStatusCB, info);
  };
  amr_status_subscribe_node_->register_amr_status_cb(amr_status_changed_callback_);
}

void AMRDaemonService::register_command_status_cb()
{
  cmd_status_completed_callback_ = [&](uint64_t request_id, uint8_t cmd_id, bool result) {
    send_cmd_status(request_id, (uint8_t)APIID::RegisterCommandStatusCB, cmd_id, result);
  };
  cmd_action_client_node_->register_commond_status_callback(cmd_status_completed_callback_);
}

void AMRDaemonService::register_amr_motion_pose_cb()
{
  motion_pose_changed_callback_ = [&](const geometry_msgs::msg::PoseStamped& pose) {
    send_amr_pose(0, (uint8_t)APIID::RegisterAMRMotionPathCB, pose);
  };
  amr_status_subscribe_node_->register_amr_motion_path_cb(motion_pose_changed_callback_);
}

void AMRDaemonService::register_send_cmd_result_cb()
{
  send_cmd_result_callback_ = [&](uint64_t request_id, uint8_t cmd_id, bool result) {
    RCLCPP_DEBUG(logger_, "register_send_cmd_result_cb, cmd+id=%d", cmd_id);
    send_cmd_result(request_id, (uint8_t)APIID::SendCmd, result);
  };
  cmd_action_client_node_->register_send_cmd_result_callback(send_cmd_result_callback_);
}

void AMRDaemonService::send_api_result(uint64_t request_id, APIID api_id, bool result)
{
  string msg = "";
  msg.append(to_string((uint8_t)api_id));
  msg.append(SOCKET_MSG_BODY_SEPARATOR);
  ApiResult tmp = ApiResult::FAIL;
  if (result) {
    tmp = ApiResult::SUCCESS;
  }
  msg.append(to_string((uint8_t)tmp));
  send_socket_msg(request_id, msg.c_str());
}

void AMRDaemonService::send_api_result(uint64_t request_id, APIID api_id, uint32_t result)
{
  string msg = "";
  msg.append(to_string((uint8_t)api_id));
  msg.append(SOCKET_MSG_BODY_SEPARATOR);
  msg.append(to_string(result));
  send_socket_msg(request_id, msg.c_str());
}

void AMRDaemonService::send_marked_info_result(uint64_t request_id, APIID api_id, int8_t result)
{
  string msg = "";
  msg.append(to_string((uint8_t)api_id));
  msg.append(SOCKET_MSG_BODY_SEPARATOR);
  msg.append(to_string(result));
  send_socket_msg(request_id, msg.c_str());
}

void AMRDaemonService::send_id_list_result(
  uint64_t request_id, APIID api_id, bool result, vector<uint32_t>& list)
{
  string msg = "";
  msg.append(to_string((uint8_t)api_id));
  msg.append(SOCKET_MSG_BODY_SEPARATOR);
  CmdStatus tmp = CmdStatus::FAILED;
  if (result) {
    tmp = CmdStatus::SUCCEEDED;
  }
  msg.append(to_string((uint8_t)tmp));

  uint32_t len = list.size();
  for(uint32_t i = 0; i < len; i++) {
    msg.append(SOCKET_MSG_BODY_SEPARATOR);
    msg.append(to_string(list[i]));
  }

  send_socket_msg(request_id, msg.c_str());
}

void AMRDaemonService::send_waypoint_result(
  uint64_t request_id, APIID api_id, bool result, point_2d& point)
{
  string msg = "";
  msg.append(to_string((uint8_t)api_id));
  msg.append(SOCKET_MSG_BODY_SEPARATOR);
  CmdStatus tmp = CmdStatus::FAILED;
  if (result) {
    tmp = CmdStatus::SUCCEEDED;
  }
  msg.append(to_string((uint8_t)tmp));

  msg.append(SOCKET_MSG_BODY_SEPARATOR);
  msg.append(to_string(point.x));
  msg.append(SOCKET_MSG_BODY_SEPARATOR);
  msg.append(to_string(point.y));
  msg.append(SOCKET_MSG_BODY_SEPARATOR);
  msg.append(to_string(point.angle));

  send_socket_msg(request_id, msg.c_str());
}

void AMRDaemonService::send_virtual_path_result(
  uint64_t request_id, APIID api_id, bool result, vector<uint32_t>& adjacent_waypoints)
{
  string msg = "";
  msg.append(to_string((uint8_t)api_id));
  msg.append(SOCKET_MSG_BODY_SEPARATOR);
  CmdStatus tmp = CmdStatus::FAILED;
  if (result) {
    tmp = CmdStatus::SUCCEEDED;
  }
  msg.append(to_string((uint8_t)tmp));

  uint32_t len = adjacent_waypoints.size();
  for(uint32_t i = 0; i < len; i++) {
    msg.append(SOCKET_MSG_BODY_SEPARATOR);
    msg.append(to_string(adjacent_waypoints[i]));
  }

  send_socket_msg(request_id, msg.c_str());
}

void AMRDaemonService::send_sub_cmd_result(uint64_t request_id, APIID api_id, bool result)
{
  string msg = "";
  msg.append(to_string((uint8_t)api_id));
  msg.append(SOCKET_MSG_BODY_SEPARATOR);
  CmdStatus tmp = CmdStatus::FAILED;
  if (result) {
    tmp = CmdStatus::SUCCEEDED;
  }
  msg.append(to_string((uint8_t)tmp));
  send_socket_msg(request_id, msg.c_str());
}

void AMRDaemonService::send_amr_pose(
      uint64_t request_id, uint8_t api_id, const geometry_msgs::msg::PoseStamped& pose)
{
  double x = pose.pose.position.x;
  double y = pose.pose.position.y;
  tf2::Quaternion quat(pose.pose.orientation.x,
                       pose.pose.orientation.y,
                       pose.pose.orientation.z,
                       pose.pose.orientation.w);
  double roll, pitch, yaw;
  tf2::Matrix3x3 m(quat);
  m.getRPY(roll, pitch, yaw);
  double z = yaw;

  string msg = "";
  msg.append(to_string(api_id));
  msg.append(SOCKET_MSG_BODY_SEPARATOR);
  msg.append(to_string(x));
  msg.append(SOCKET_MSG_BODY_SEPARATOR);
  msg.append(to_string(y));
  msg.append(SOCKET_MSG_BODY_SEPARATOR);
  msg.append(to_string(z));

  send_socket_msg(request_id, msg.c_str());
}

void AMRDaemonService::send_amr_map(
      uint64_t request_id, const nav_msgs::msg::OccupancyGrid& map)
{
  uint32_t width = map.info.width;
  uint32_t height = map.info.height;
  float resolution = map.info.resolution;

  string msg = "";
  uint8_t api_id = (uint8_t)APIID::GetMap;
  msg.append(to_string(api_id));
  msg.append(SOCKET_MSG_BODY_SEPARATOR);
  msg.append(to_string(width));
  msg.append(SOCKET_MSG_BODY_SEPARATOR);
  msg.append(to_string(height));
  msg.append(SOCKET_MSG_BODY_SEPARATOR);
  msg.append(to_string(resolution));

  int8_t data;
  for(uint32_t i = 0; i < width * height; i++) {
    data = map.data[i];
    msg.append(SOCKET_MSG_BODY_SEPARATOR);
    msg.append(to_string(data));
  }

  send_socket_msg(request_id, msg.c_str());
}

void AMRDaemonService::send_amr_status_info(
      uint64_t request_id, const amr_interfaces::msg::AMRStatus& info)
{
  string msg = "";
  uint8_t api_id = (uint8_t)APIID::GetAMRStatus;
  msg.append(to_string(api_id));
  msg.append(SOCKET_MSG_BODY_SEPARATOR);

  //index = 0
  msg.append(to_string(info.status_change_id));
  msg.append(SOCKET_MSG_BODY_SEPARATOR);

  //index = 1
  uint8_t tmp = info.amr_exception ? 1 : 0;
  msg.append(to_string(tmp));
  msg.append(SOCKET_MSG_BODY_SEPARATOR);

  //index = 2
  msg.append(to_string(info.error_code));
  msg.append(SOCKET_MSG_BODY_SEPARATOR);

  //index = 3~5
  geometry_msgs::msg::PoseStamped pose;
  double x = pose.pose.position.x;
  double y = pose.pose.position.y;
  tf2::Quaternion quat(pose.pose.orientation.x,
                       pose.pose.orientation.y,
                       pose.pose.orientation.z,
                       pose.pose.orientation.w);
  double roll, pitch, yaw;
  tf2::Matrix3x3 m(quat);
  m.getRPY(roll, pitch, yaw);
  double z = yaw;
  msg.append(to_string(x));
  msg.append(SOCKET_MSG_BODY_SEPARATOR);
  msg.append(to_string(y));
  msg.append(SOCKET_MSG_BODY_SEPARATOR);
  msg.append(to_string(z));
  msg.append(SOCKET_MSG_BODY_SEPARATOR);

  //index = 6
  msg.append(to_string(info.current_state));
  msg.append(SOCKET_MSG_BODY_SEPARATOR);

  //index = 7
  msg.append(to_string(info.battery_level));
  msg.append(SOCKET_MSG_BODY_SEPARATOR);

  //index = 8~10
  msg.append(to_string(info.linear_vel.x));
  msg.append(SOCKET_MSG_BODY_SEPARATOR);
  msg.append(to_string(info.linear_vel.y));
  msg.append(SOCKET_MSG_BODY_SEPARATOR);
  msg.append(to_string(info.linear_vel.z));
  msg.append(SOCKET_MSG_BODY_SEPARATOR);

  //index = 11~13
  msg.append(to_string(info.linear_acc.x));
  msg.append(SOCKET_MSG_BODY_SEPARATOR);
  msg.append(to_string(info.linear_acc.y));
  msg.append(SOCKET_MSG_BODY_SEPARATOR);
  msg.append(to_string(info.linear_acc.z));
  msg.append(SOCKET_MSG_BODY_SEPARATOR);

  //index = 14~16
  msg.append(to_string(info.angular_vel.x));
  msg.append(SOCKET_MSG_BODY_SEPARATOR);
  msg.append(to_string(info.angular_vel.y));
  msg.append(SOCKET_MSG_BODY_SEPARATOR);
  msg.append(to_string(info.angular_vel.z));
  msg.append(SOCKET_MSG_BODY_SEPARATOR);

  //index = 17~19
  msg.append(to_string(info.angular_acc.x));
  msg.append(SOCKET_MSG_BODY_SEPARATOR);
  msg.append(to_string(info.angular_acc.y));
  msg.append(SOCKET_MSG_BODY_SEPARATOR);
  msg.append(to_string(info.angular_acc.z));
  msg.append(SOCKET_MSG_BODY_SEPARATOR);

  //index = 20~22
  msg.append(to_string(info.map.info.resolution));
  msg.append(SOCKET_MSG_BODY_SEPARATOR);
  msg.append(to_string(info.map.info.width));
  msg.append(SOCKET_MSG_BODY_SEPARATOR);
  msg.append(to_string(info.map.info.height));
  msg.append(SOCKET_MSG_BODY_SEPARATOR);

  //index = 23
  msg.append(to_string(info.mileage));

  //index = 24, TODO:std_msgs/Header header

  send_socket_msg(request_id, msg.c_str());
}

void AMRDaemonService::send_status_info(
      uint64_t request_id, uint8_t api_id, const amr_interfaces::msg::AMRStatus& info)
{
  string msg = "";
  msg.append(to_string(api_id));
  msg.append(SOCKET_MSG_BODY_SEPARATOR);
  uint8_t status_change_id = info.status_change_id;
  msg.append(to_string(status_change_id));
  msg.append(SOCKET_MSG_BODY_SEPARATOR);
  uint8_t tmp;
  switch((StatusID)status_change_id) {
    case StatusID::AMR_Exception:
      {
        tmp = info.amr_exception ? 1 : 0;
        msg.append(to_string(tmp));
        msg.append(SOCKET_MSG_BODY_SEPARATOR);
        tmp = info.error_code;
        msg.append(to_string(tmp));
        break;
      }
    case StatusID::Battery_Level:
      {
        tmp = info.battery_level;
        msg.append(to_string(tmp));
        break;
      }
    case StatusID::Map:
      {
        uint32_t width = info.map.info.width;
        msg.append(to_string(width));
        msg.append(SOCKET_MSG_BODY_SEPARATOR);
        uint32_t height = info.map.info.height;
        msg.append(to_string(height));
        msg.append(SOCKET_MSG_BODY_SEPARATOR);
        double resolution = info.map.info.resolution;
        msg.append(to_string(resolution));
        break;
      }
    case StatusID::Pose:
      {
        geometry_msgs::msg::PoseStamped pose = info.current_pose;
        double x = pose.pose.position.x;
        double y = pose.pose.position.y;
        tf2::Quaternion quat(pose.pose.orientation.x,
                       pose.pose.orientation.y,
                       pose.pose.orientation.z,
                       pose.pose.orientation.w);
        double roll, pitch, yaw;
        tf2::Matrix3x3 m(quat);
        m.getRPY(roll, pitch, yaw);
        double z = yaw;
        msg.append(to_string(x));
        msg.append(SOCKET_MSG_BODY_SEPARATOR);
        msg.append(to_string(y));
        msg.append(SOCKET_MSG_BODY_SEPARATOR);
        msg.append(to_string(z));
        break;
      }
    case StatusID::State_Machine:
      {
        tmp = info.current_state;
        msg.append(to_string(tmp));
        break;
      }
    case StatusID::Wheel:
      {
        msg.append(to_string(info.linear_vel.x));
        msg.append(SOCKET_MSG_BODY_SEPARATOR);
        msg.append(to_string(info.linear_vel.y));
        msg.append(SOCKET_MSG_BODY_SEPARATOR);
        msg.append(to_string(info.linear_vel.z));
        msg.append(SOCKET_MSG_BODY_SEPARATOR);
        msg.append(to_string(info.linear_acc.x));
        msg.append(SOCKET_MSG_BODY_SEPARATOR);
        msg.append(to_string(info.linear_acc.y));
        msg.append(SOCKET_MSG_BODY_SEPARATOR);
        msg.append(to_string(info.linear_acc.z));
        msg.append(SOCKET_MSG_BODY_SEPARATOR);
        msg.append(to_string(info.angular_vel.x));
        msg.append(SOCKET_MSG_BODY_SEPARATOR);
        msg.append(to_string(info.angular_vel.y));
        msg.append(SOCKET_MSG_BODY_SEPARATOR);
        msg.append(to_string(info.angular_vel.z));
        msg.append(SOCKET_MSG_BODY_SEPARATOR);
        msg.append(to_string(info.angular_acc.x));
        msg.append(SOCKET_MSG_BODY_SEPARATOR);
        msg.append(to_string(info.angular_acc.y));
        msg.append(SOCKET_MSG_BODY_SEPARATOR);
        msg.append(to_string(info.angular_acc.z));
        msg.append(SOCKET_MSG_BODY_SEPARATOR);
        msg.append(to_string(info.mileage));
        break;
      }
    default:
        RCLCPP_DEBUG(logger_, "Ingore all status info updating");
        return;
  }
  send_socket_msg(request_id, msg.c_str());
}

void AMRDaemonService::send_cmd_status(
      uint64_t request_id, uint8_t api_id, uint8_t cmd_id, bool result)
{
  string msg = "";
  msg.append(to_string(api_id));
  msg.append(SOCKET_MSG_BODY_SEPARATOR);
  msg.append(to_string(cmd_id));
  msg.append(SOCKET_MSG_BODY_SEPARATOR);
  CmdStatus tmp = result ? CmdStatus::SUCCEEDED : CmdStatus::FAILED;
  msg.append(to_string((uint8_t)tmp));

  send_socket_msg(request_id, msg.c_str());
}

void AMRDaemonService::send_cmd_result(
      uint64_t request_id, uint8_t api_id, bool result)
{
  string msg = "";
  msg.append(to_string(api_id));
  msg.append(SOCKET_MSG_BODY_SEPARATOR);
  CmdStatus tmp = result ? CmdStatus::SUCCEEDED : CmdStatus::FAILED;
  msg.append(to_string((uint8_t)tmp));

  send_socket_msg(request_id, msg.c_str());
}

void AMRDaemonService::send_narrow_area_result(
     uint64_t request_id, APIID api_id, bool result, vector<double>& area) {
  string msg = "";
  msg.append(to_string((uint8_t)api_id));
  msg.append(SOCKET_MSG_BODY_SEPARATOR);
  ApiResult tmp = ApiResult::FAIL;
  if (result) {
    tmp = ApiResult::SUCCESS;
  }
  msg.append(to_string((uint8_t)tmp));

  uint32_t len = area.size();
  for(uint32_t i = 0; i < len; i++) {
    msg.append(SOCKET_MSG_BODY_SEPARATOR);
    msg.append(to_string(area[i]));
  }

  send_socket_msg(request_id, msg.c_str());
}

void AMRDaemonService::send_marked_point_result(
     uint64_t request_id, APIID api_id, bool result, vector<point_2d>& points) {
  string msg = "";
  msg.append(to_string((uint8_t)api_id));
  msg.append(SOCKET_MSG_BODY_SEPARATOR);
  ApiResult tmp = ApiResult::FAIL;
  if (result) {
    tmp = ApiResult::SUCCESS;
  }
  msg.append(to_string((uint8_t)tmp));

  uint32_t len = points.size();
  for(uint32_t i = 0; i < len; i++) {
    msg.append(SOCKET_MSG_BODY_SEPARATOR);
    msg.append(to_string(points[i].x));
    msg.append(SOCKET_MSG_BODY_SEPARATOR);
    msg.append(to_string(points[i].y));
    msg.append(SOCKET_MSG_BODY_SEPARATOR);
    msg.append(to_string(points[i].angle));
  }

  send_socket_msg(request_id, msg.c_str());
}

void AMRDaemonService::send_arm_pose_result(
  uint64_t request_id, APIID api_id, bool result, vector<double>& pose)
{
  string msg = "";
  msg.append(to_string((uint8_t)api_id));
  msg.append(SOCKET_MSG_BODY_SEPARATOR);
  CmdStatus tmp = CmdStatus::FAILED;
  if (result) {
    tmp = CmdStatus::SUCCEEDED;
  }
  msg.append(to_string((uint8_t)tmp));

  uint32_t len = pose.size();
  for(uint32_t i = 0; i < len; i++) {
    msg.append(SOCKET_MSG_BODY_SEPARATOR);
    msg.append(to_string(pose[i]));
  }

  send_socket_msg(request_id, msg.c_str());
}

// SOCKET METHOD
// =============================================================================================
void AMRDaemonService::init_socket()
{
  int ret = 0;
  unlink(SERVER_SOCKET_PATH);
  // create socket
  socket_server_fd_ = socket(AF_LOCAL, SOCK_STREAM, 0);
  if (socket_server_fd_ < 0) {
    RCLCPP_INFO(logger_,"Create socket failed");
    return;
  }

  RCLCPP_INFO(logger_,"Create socket...");

  // bind socket
  struct sockaddr_un server_addr;
  server_addr.sun_family = AF_LOCAL;
  snprintf(server_addr.sun_path, strlen(SERVER_SOCKET_PATH) + 1, SERVER_SOCKET_PATH);
  unlink(SERVER_SOCKET_PATH);
  RCLCPP_INFO(logger_, "sun_path= %s", server_addr.sun_path);
  ret = bind(socket_server_fd_, (struct sockaddr *)&server_addr, sizeof(server_addr));
  if (ret < 0) {
    RCLCPP_INFO(logger_, "Bind socket %s failed", SERVER_SOCKET_PATH);
    return;
  }

  //listen socket
  ret = listen(socket_server_fd_, 100);
  if (ret != 0) {
    RCLCPP_ERROR(logger_, "Error on socket listen");
    return;
  }

  //waiting for socket connection
  struct sockaddr_un client_addr;
  unsigned int len = sizeof(client_addr);
  socket_client_fd_ = accept(socket_server_fd_, (struct sockaddr *)&client_addr, &len);
  if (socket_client_fd_ == -1) {
    RCLCPP_ERROR(logger_, "Error on socket accpet");
    return;
  }
  RCLCPP_INFO(logger_, "Accept client socket: %s, %d",
      client_addr.sun_path, socket_client_fd_);

  socket_disconnection_ = false;
  // create receive thread
  auto fun = [this]() -> void {
    pthread_setname_np(pthread_self(), "socket_msg");
    receive_socket_msg();
  };
  thread_ = std::make_shared<std::thread>(fun);
  RCLCPP_INFO(logger_, "Initialize socket %s successfully", SERVER_SOCKET_PATH);
}

void AMRDaemonService::init_socket_daemon()
{
  // create daemon thread
  auto fun = [this]() -> void {
    pthread_setname_np(pthread_self(), "socket_daemon");
    reinitialize_socket();
  };
  daemon_thread_ = std::make_shared<std::thread>(fun);
  RCLCPP_INFO(logger_, "Initialize socket daemon thread successfully");
}

void AMRDaemonService::release_socket()
{
  close(socket_server_fd_);
  if (thread_ && thread_->joinable()) {
    thread_->detach();
    thread_ = nullptr;
  }
  RCLCPP_INFO(logger_, "Release socket %s successfully", SERVER_SOCKET_PATH);
}

void AMRDaemonService::reinitialize_socket()
{
  while(1) {
    if(socket_disconnection_) {
       release_socket();
       init_socket();
    }
    wait();
  }
}

void AMRDaemonService::wait()
{
  std::unique_lock<std::mutex> lck(socket_mtx_);
  cv_.wait(lck);
}

void AMRDaemonService::notify_socket_reinitialize()
{
  socket_disconnection_ = true;
  cv_.notify_one();
}

void AMRDaemonService::send_socket_msg(uint64_t id, const char* msg_body)
{
  char buf[SOCKET_MSG_SIZE_MAX];
  uint32_t msg_body_len = strlen(msg_body);

  if ((nullptr == msg_body) || (msg_body_len == 0)) {
    RCLCPP_INFO(logger_, "Socket msg is invalid");
    return;
  }

  RCLCPP_DEBUG(logger_, "Socket message msg_body_len:%u", msg_body_len);
  // send_message = MSG_ID + MSG_SEPARATOR + msg_body_len + MSG_SEPARATOR +  msg_body
  std::string msg_separator = SOCKET_MSG_SEPARATOR;
  std::string msg_header = "";
  msg_header.append(std::to_string(id));
  msg_header.append(msg_separator);
  msg_header.append(std::to_string(msg_body_len));
  msg_header.append(msg_separator);
  uint32_t msg_header_len = msg_header.size();
  uint64_t socket_msg_body_size_max = SOCKET_MSG_SIZE_MAX - msg_header_len;

  if (msg_body_len <= socket_msg_body_size_max) {
    memset(buf, 0x00, SOCKET_MSG_SIZE_MAX + 1);//add end char
    memcpy(buf, (const char*)msg_header.c_str(), msg_header_len);
    memcpy(buf + msg_header_len, msg_body, msg_body_len);
    uint32_t msg_len = strlen(buf);
    int sent_len = send(socket_client_fd_, buf, msg_len, 0);
    if (sent_len < 0) {
      RCLCPP_INFO(logger_, "Send socket msg failed, sent_len:%d, error:%s",
              sent_len, strerror(errno));
      return;
    }
    RCLCPP_INFO(logger_, "Send socket msg(%s) successful, header_len:%d, body_len:%d, sent_len:%d",
           buf, msg_header_len, msg_body_len, sent_len);
    return;
  } else {
    uint32_t total_sent_body_len = 0;
    while(1) {
      memset(buf, 0x00, SOCKET_MSG_SIZE_MAX + 1);//add end char
      uint32_t unsend_body_len = msg_body_len - total_sent_body_len;
      uint32_t send_body_len = 0;
      if (unsend_body_len > socket_msg_body_size_max) {
        send_body_len = socket_msg_body_size_max;
      } else {
        send_body_len = unsend_body_len;
      }
      RCLCPP_INFO(logger_, "to_send_body_len:%u, unsend_body_len=%u, total_sent_body_len=%u",
            send_body_len, unsend_body_len, total_sent_body_len);
      memcpy(buf, (const char*)msg_header.c_str(), msg_header_len);
      memcpy(buf + msg_header_len, msg_body + total_sent_body_len, send_body_len);

      uint32_t send_len = msg_header_len + send_body_len;

      int res = send(socket_client_fd_, buf, send_len, 0);
      if (res < 0) {
        RCLCPP_INFO(logger_, "Send socket message failed, res:%d", res);
        return;
      }
      RCLCPP_INFO(logger_, "Send socket msg(%s), header_len:%d, body_len:%d, total_body_len:%d",
           buf, msg_header_len, send_body_len, msg_body_len);

      total_sent_body_len += send_body_len;
      if (total_sent_body_len == msg_body_len) {
        break;
      } else if (total_sent_body_len > msg_body_len) {
        RCLCPP_INFO(logger_, "Send socket msg failed, msg_body_len:%u, total_sent_body_len:%u",
                  msg_body_len, total_sent_body_len);
        return;
      }
    }
    RCLCPP_INFO(logger_, "Send socket msg body(%d) successfully", total_sent_body_len);
  }
}

void AMRDaemonService::receive_socket_msg()
{
  char buf[SOCKET_MSG_SIZE_MAX];
  uint64_t long_msg_body_total_len;
  uint64_t received_long_msg_body_total_len;
  bool receiving_long_msg = false;
  string long_msg_body_str;
  uint64_t long_msg_id;

  while(1) {
    // recevie socket message
    memset(buf, 0x00, sizeof(buf));
    int recv_len = recv(socket_client_fd_, buf, sizeof(buf), 0);
    if (recv_len <= 0) {
      RCLCPP_INFO(logger_, "Socket maybe disconnect, result:%d", recv_len);
      notify_socket_reinitialize();
      return;
    }
    RCLCPP_INFO(logger_, "Receive socket message(%s), len=%d", buf, recv_len);

    string msg_separator = SOCKET_MSG_SEPARATOR;
    string msg_id_str = "";
    string msg_len_str = "";
    string msg_body_str = "";
    int separator_count = SOCKET_MSG_SEPARATOR_ID_INDEX;
    for(int i = 0; i < recv_len; i++) {
      char tmp = buf[i];
      RCLCPP_DEBUG(logger_, "tmp=%c", tmp);
      if (separator_count == 0) {
        //parse msg id
        if (tmp != *(msg_separator.c_str())) {
          msg_id_str.append(1, tmp);
        } else {
          separator_count = SOCKET_MSG_SEPARATOR_LENGTH_INDEX;
        }
      } else if (separator_count == 1) {
        //parse msg length
        if (tmp != *(msg_separator.c_str())) {
          msg_len_str.append(1, tmp);
        } else {
          separator_count = SOCKET_MSG_SEPARATOR_BODY_INDEX;
        }
      } else if (separator_count == 2) {
          //parse msg body
        if (tmp != *(msg_separator.c_str())) {
          msg_body_str.append(1, tmp);
        }
      }
    }
    uint64_t msg_id = std::stoul(msg_id_str);
    uint32_t msg_body_len = std::stoi(msg_len_str);
    uint64_t received_msg_len = msg_body_str.size();

    //handle long message
    if ((received_msg_len < msg_body_len) && !receiving_long_msg) {
      receiving_long_msg = true;
      long_msg_body_total_len = msg_body_len;
      long_msg_id = msg_id;
      RCLCPP_INFO(logger_, "Received long msg, total size=%ld, msg id=%ld",
            long_msg_body_total_len, long_msg_id);
    }

    if (receiving_long_msg && (msg_id == long_msg_id)) {
      received_long_msg_body_total_len += received_msg_len;
      long_msg_body_str.append(msg_body_str);
      if (received_long_msg_body_total_len < long_msg_body_total_len) {
        RCLCPP_INFO(logger_, "Received long msg(%ld), total=%ld, total_received_len=%ld, continue...",
              received_msg_len, long_msg_body_total_len, received_long_msg_body_total_len);
        continue;
      } else {
        RCLCPP_INFO(logger_, "Received long msg completed, total=%ld, total_received_len=%ld",
              long_msg_body_total_len, received_long_msg_body_total_len);
        parse_socket_msg_to_api(long_msg_id, long_msg_body_str);
        receiving_long_msg = false;
        long_msg_body_total_len = 0;
        received_long_msg_body_total_len = 0;
        long_msg_id = 0;
        long_msg_body_str = "";
        continue;
      }
    }

    parse_socket_msg_to_api(msg_id, msg_body_str);
    RCLCPP_DEBUG(logger_, "Receive msg id(%ld), len(%d), body(%s)",
                 msg_id, msg_body_len, msg_body_str.c_str());
  }
}

void AMRDaemonService::parse_socket_msg_to_api(uint64_t api_request_id, string& msg)
{
  if (msg.empty()) {
    RCLCPP_INFO(logger_, "Socket msg is null");
    return;
  }
  uint8_t api_id = get_api_id(msg);

  RCLCPP_INFO(logger_, "Receive API request, request id:%lu, API id:%s",
         api_request_id, StringUtil::api_id_to_string(api_id).c_str());

  switch((APIID)api_id) {
    case APIID::InitAMR:
      int_amr(api_request_id);
      break;
    case APIID::ReleaseAMR:
      release_amr(api_request_id);
      break;
    case APIID::GetMap:
      get_amr_map(api_request_id);
      break;
    case APIID::GetAMRPose:
      get_amr_pose(api_request_id);
      break;
    case APIID::GetAMRStatus:
      get_amr_status_info(api_request_id);
      break;
    case APIID::SendCmd:
    {
      geometry_msgs::msg::PoseStamped pose;
      nav_msgs::msg::Path path;

      uint8_t cmd = get_cmd(msg);
      if (cmd == (uint8_t)Command::P2PNav) {
        get_pose(msg, pose);
      } else if (cmd == (uint8_t)Command::FollowPath) {
        get_path(msg, path);
      }
      handle_command(api_request_id, cmd, pose, path);
      break;
    }
    case APIID::SendSubCmd:
    {
      uint8_t sub_cmd = get_sub_cmd(msg);
      handle_sub_cmd(api_request_id, sub_cmd);
      break;
    }
    case APIID::RegisterAMRMotionPathCB:
      register_amr_motion_pose_cb();
      break;
    case APIID::RegisterCommandStatusCB:
      register_command_status_cb();
      break;
    case APIID::RegisterAMRStatusCB:
      register_amr_status_cb();
      break;
    case APIID::EnableDeveloperMode:
    {
        bool enable = get_developer_mode_param(msg);
        set_developer_mode(enable);
        break;
    }
    case APIID::ME_Completed:
      me_completed(api_request_id);
      break;
    case APIID::AddMarkedNarrowArea:
    {
      narrow_area area;
      get_marked_narrow_area(msg, area);
      add_marked_narrow_area(api_request_id, area);
      break;
    }
    case APIID::AddMarkedPoint:
    {
      point_2d point;
      get_point(msg, point);
      add_marked_point(api_request_id, point);
      break;
    }
    case APIID::GetMarkedNarrowAreaList:
      get_marked_narrow_area_list(api_request_id);
      break;
    case APIID::GetMarkedPointList:
    {
      uint32_t id = get_narrow_area_id(msg);
      get_marked_point_list(api_request_id, id);
      break;
    }
    case APIID::DeleteMarkedNarrowArea:
    {
      uint32_t id = get_narrow_area_id(msg);
      delete_marked_narrow_area(api_request_id, id);
      break;
    }
    case APIID::DeleteMarkedPoint:
    {
      point_2d point;
      get_point(msg, point);
      delete_marked_point(api_request_id, point);
      break;
    }
    case APIID::ChangeMode:
    {
      uint8_t mode = get_mode(msg);
      change_mode(api_request_id, mode);
      break;
    }
    case APIID::AdjustAngle:
    {
      double angle = get_angle_or_linear_odom(msg);
      adjust_angle(api_request_id, angle);
      break;
    }
    case APIID::AdjustLinearOdom:
    {
      double odom = get_angle_or_linear_odom(msg);
      adjust_linear_odom(api_request_id, odom);
      break;
    }
    case APIID::CheckAnchorPoint:
    {
      check_anchor_point(api_request_id);
      break;
    }
    case APIID::AddWaypoint:
    {
      point_2d point;
      get_point(msg, point);
      add_waypoint(api_request_id, point);
      break;
    }
    case APIID::RemoveWaypoint:
    {
      uint32_t id = get_id(msg);
      remove_waypoint(api_request_id, id);
      break;
    }
    case APIID::GetWaypointIDList:
    {
      get_waypoint_id_list(api_request_id);
      break;
    }
    case APIID::GetWaypoint:
    {
      uint32_t id = get_id(msg);
      get_waypoint(api_request_id, id);
      break;
    }
    case APIID::AddVirtualPath:
    {
      uint32_t waypoint_id;
      vector<uint32_t> adjacent_waypoints;
      get_virtual_path_info(msg, waypoint_id, adjacent_waypoints);
      add_virtual_path(api_request_id, waypoint_id, adjacent_waypoints);
      break;
    }
    case APIID::RemoveVirtualPath:
    {
      uint32_t waypoint_id;
      vector<uint32_t> adjacent_waypoints;
      get_virtual_path_info(msg, waypoint_id, adjacent_waypoints);
      remove_virtual_path(api_request_id, waypoint_id, adjacent_waypoints);
      break;
    }
    case APIID::GetVirtualPath:
    {
      uint32_t id = get_id(msg);
      get_virtual_path(api_request_id, id);
      break;
    }
    case APIID::AddTargetWaypoint:
    {
      point_2d point;
      get_point(msg, point);
      add_target_waypoint(api_request_id, point);
      break;
    }
    case APIID::RecordCompensatedPosition:
    {
      uint32_t id = get_id(msg);
      record_compensated_position(api_request_id, id);
      break;
    }
    case APIID::RemoveCompensatedPosition:
    {
      uint32_t id = get_id(msg);
      remove_compensated_position(api_request_id, id);
      break;
    }
    case APIID::GetCompensatedPositionList:
    {
      get_compensated_position_list(api_request_id);
      break;
    }
    case APIID::CompensatePosition:
    {
      uint32_t id = get_id(msg);
      compensate_position(api_request_id, id);
      break;
    }
    case APIID::GetARMMode:
    {
      get_arm_mode(api_request_id);
      break;
    }
    case APIID::SetARMMode:
    {
      uint8_t mode = get_mode(msg);
      set_arm_mode(api_request_id, mode);
      break;
    }
    case APIID::MoveARMTcpPose:
    {
      vector<double> pose;
      get_arm_pose(msg, pose);
      move_arm_tcp_pose(api_request_id, pose);
      break;
    }
    case APIID::GetARMTcpPose:
    {
      get_arm_tcp_pose(api_request_id);
      break;
    }
    case APIID::ARMTargetReachable:
    {
      vector<double> pose;
      get_arm_pose(msg, pose);
      arm_target_reachable(api_request_id, pose);
      break;
    }
    default:
      RCLCPP_ERROR(logger_, "request id:%lu, API id:%d",
                  api_request_id, api_id);
      break;
  }
}

uint8_t AMRDaemonService::get_api_id(string& msg)
{
  //msg = api_id + "," + cmd + "," + "pose1.x" + "," + "pose1.y" + "," + "pose1.z" + ...
  string tmp;
  size_t api_id_index = msg.find(SOCKET_MSG_BODY_SEPARATOR);
  if (api_id_index != string::npos) {
    tmp = msg.substr(0, api_id_index);
  } else {
    tmp = msg.substr(0);
  }
  uint8_t id = stoi(tmp);
  RCLCPP_DEBUG(logger_, "get api id = %d", id);
  return id;
}

uint8_t AMRDaemonService::get_cmd(string& msg)
{
  //msg = api_id + "," + cmd + "," + "pose1.x" + "," + "pose1.y" + "," + "pose1.z" + ...
  std::string tmp;
  size_t api_id_index = msg.find(SOCKET_MSG_BODY_SEPARATOR);
  size_t start_index = api_id_index + 1;
  size_t cmd_index = msg.find(SOCKET_MSG_BODY_SEPARATOR, start_index);
  uint16_t len = cmd_index - start_index;
  tmp = msg.substr(start_index, len);
  uint8_t cmd = stoi(tmp);
  RCLCPP_INFO(logger_, "get cmd = %s",
         StringUtil::cmd_to_string(cmd).c_str());
  return cmd;
}

uint8_t AMRDaemonService::get_sub_cmd(string& msg)
{
  //msg = api_id + "," + sub_cmd
  std::string tmp;
  size_t api_id_index = msg.find(SOCKET_MSG_BODY_SEPARATOR);
  size_t start_index = api_id_index + 1;
  tmp = msg.substr(start_index);
  uint8_t cmd = stoi(tmp);
  RCLCPP_INFO(logger_, "get sub cmd = %s",
          StringUtil::subcmd_to_string(cmd).c_str());
  return cmd;
}

bool AMRDaemonService::get_developer_mode_param(string& msg)
{
  //msg = api_id + "," + param
  size_t api_id_index = msg.find(SOCKET_MSG_BODY_SEPARATOR);
  size_t start_index = api_id_index + 1;
  string tmp = msg.substr(start_index);
  uint8_t result = stoi(tmp);
  RCLCPP_INFO(logger_, "result = %d", result);
  if (result == (uint8_t)BoolValue::True) {
    return true;
  }
  return false;
}

void AMRDaemonService::get_path(string& msg, nav_msgs::msg::Path& path)
{
  // # Indicates the frame_id of the path.
  // std_msgs/Header header

  // # Array of poses to follow.
  // geometry_msgs/PoseStamped[] poses

  // not send std_msgs/Header

  //msg = api_id + "," + cmd + "," + "pose1.x" + "," + "pose1.y" + "," + "pose1.z" + ...
  path.header.stamp = clock.now();
  path.header.frame_id = "map";

  std::string tmp;
  size_t start_index = 0;
  size_t current_index = msg.find(SOCKET_MSG_BODY_SEPARATOR);
  vector<double> pose_info;
  uint8_t separator_count = 0;
  while (current_index != string::npos) {
    separator_count++;
    if (separator_count > 2) {
      if (current_index > start_index) {
        uint16_t len = current_index - start_index;
        tmp = msg.substr(start_index, len);
        pose_info.push_back(stod(tmp));
      }
    }
    start_index = current_index + 1;
    current_index = msg.find(SOCKET_MSG_BODY_SEPARATOR, start_index);
  }
  if (start_index != msg.size()) {
    tmp = msg.substr(start_index);
    pose_info.push_back(stod(tmp));
  }
  uint32_t info_len = pose_info.size();
  RCLCPP_INFO(logger_, "info_len=%d", info_len);
  uint32_t pose_index = 0;
  string print_pose_str = "";

  for (uint32_t i = 0; i < info_len; i += 3) {
    double x = pose_info[i];
    double y = pose_info[i + 1];
    double z = pose_info[i + 2];
    geometry_msgs::msg::PoseStamped pose;
    generate_pose(x, y, z, pose);
    path.poses.push_back(pose);
    pose_index++;
    print_pose_str.append("(");
    print_pose_str.append(to_string(x));
    print_pose_str.append(SOCKET_MSG_BODY_SEPARATOR);
    print_pose_str.append(to_string(y));
    print_pose_str.append(SOCKET_MSG_BODY_SEPARATOR);
    print_pose_str.append(to_string(z));
    print_pose_str.append(")");
  }
  RCLCPP_INFO(logger_, "path= %s, len = %d", print_pose_str.c_str(), pose_index);
}

void AMRDaemonService::get_pose(string& msg, geometry_msgs::msg::PoseStamped& pose)
{
  //msg = api_id + "," + cmd + "," + "pose.x" + "," + "pose.y" + "," + "pose.z"
  std::string tmp;
  size_t api_id_index = msg.find(SOCKET_MSG_BODY_SEPARATOR);
  size_t start_index = api_id_index + 1;
  size_t cmd_index = msg.find(SOCKET_MSG_BODY_SEPARATOR, start_index);

  start_index = cmd_index + 1;
  size_t pose_x_index = msg.find(SOCKET_MSG_BODY_SEPARATOR, start_index);
  uint16_t len = pose_x_index - start_index;
  tmp = msg.substr(start_index, len);
  double x = stod(tmp);

  start_index = pose_x_index + 1;
  size_t pose_y_index = msg.find(SOCKET_MSG_BODY_SEPARATOR, start_index);
  len = pose_y_index - start_index;
  tmp = msg.substr(start_index, len);
  double y = stod(tmp);

  start_index = pose_y_index + 1;
  tmp = msg.substr(start_index);
  double z = stod(tmp);

  RCLCPP_INFO(logger_, "pose.x = %f, pose.y = %f, pose.z = %f", x, y, z);

  generate_pose(x, y, z, pose);
}

void AMRDaemonService::get_marked_narrow_area(string& msg, narrow_area& area)
{
  //msg = api_id + "," + area.x1 + "," + area.y1 + "," + area.x2 + "," + area.y2 + "," + area.x3
  //      + "," + area.y3 + "," + area.x4 + "," + area.y4
  std::string tmp;
  size_t start_index = 0;
  size_t current_index = msg.find(SOCKET_MSG_BODY_SEPARATOR);
  vector<double> info;
  uint8_t separator_count = 0;
  while (current_index != string::npos) {
    separator_count++;
    if (separator_count > 1) {
      if (current_index > start_index) {
        uint16_t len = current_index - start_index;
        tmp = msg.substr(start_index, len);
        info.push_back(stod(tmp));
      }
    }
    start_index = current_index + 1;
    current_index = msg.find(SOCKET_MSG_BODY_SEPARATOR, start_index);
  }
  if (start_index != msg.size()) {
    tmp = msg.substr(start_index);
    info.push_back(stod(tmp));
  }

  area.x1 = info[0];
  area.y1 = info[1];
  area.x2 = info[2];
  area.y2 = info[3];
  area.x3 = info[4];
  area.y3 = info[5];
  area.x4 = info[6];
  area.y4 = info[7];

  RCLCPP_INFO(logger_, "narrow_area(%f,%f,%f,%f,%f,%f,%f,%f)",
      area.x1, area.y1, area.x2, area.y2, area.x3, area.y3, area.x4, area.y4);
}

uint8_t AMRDaemonService::get_narrow_area_id(string& msg)
{
  //msg = api_id + "," + narrow_area_id
  size_t api_id_index = msg.find(SOCKET_MSG_BODY_SEPARATOR);
  size_t start_index = api_id_index + 1;
  string tmp = msg.substr(start_index);
  uint8_t result = stoi(tmp);
  RCLCPP_INFO(logger_, "narrow_area_id = %d", result);
  return result;
}

void AMRDaemonService::get_point(string& msg, point_2d& point)
{
  //msg = api_id + "," + point.x + "," + point.y + "," + point.angle
  std::string tmp;
  size_t start_index = 0;
  size_t current_index = msg.find(SOCKET_MSG_BODY_SEPARATOR);
  vector<double> info;
  uint8_t separator_count = 0;
  while (current_index != string::npos) {
    separator_count++;
    if (separator_count > 1) {
      if (current_index > start_index) {
        uint16_t len = current_index - start_index;
        tmp = msg.substr(start_index, len);
        info.push_back(stod(tmp));
      }
    }
    start_index = current_index + 1;
    current_index = msg.find(SOCKET_MSG_BODY_SEPARATOR, start_index);
  }
  if (start_index != msg.size()) {
    tmp = msg.substr(start_index);
    info.push_back(stod(tmp));
  }

  point.x = info[0];
  point.y = info[1];
  point.angle = info[2];
  RCLCPP_INFO(logger_, "get point(%f,%f,%f)", point.x, point.y, point.angle);
}

void AMRDaemonService::get_arm_pose(string& msg, vector<double>& pose)
{
  //msg = api_id + "," + "x" + "," + "y" + "," + "z" + "," + "rx" + "," + "ry" + "," + "rz"
  std::string tmp;
  size_t api_id_index = msg.find(SOCKET_MSG_BODY_SEPARATOR);
  size_t start_index = api_id_index + 1;

  size_t x_index = msg.find(SOCKET_MSG_BODY_SEPARATOR, start_index);
  uint16_t len = x_index - start_index;
  tmp = msg.substr(start_index, len);
  double x = stod(tmp);

  start_index = x_index + 1;
  size_t y_index = msg.find(SOCKET_MSG_BODY_SEPARATOR, start_index);
  len = y_index - start_index;
  tmp = msg.substr(start_index, len);
  double y = stod(tmp);

  start_index = y_index + 1;
  size_t z_index = msg.find(SOCKET_MSG_BODY_SEPARATOR, start_index);
  len = z_index - start_index;
  tmp = msg.substr(start_index, len);
  double z = stod(tmp);

  start_index = z_index + 1;
  size_t rx_index = msg.find(SOCKET_MSG_BODY_SEPARATOR, start_index);
  len = rx_index - start_index;
  tmp = msg.substr(start_index, len);
  double rx = stod(tmp);

  start_index = rx_index + 1;
  size_t ry_index = msg.find(SOCKET_MSG_BODY_SEPARATOR, start_index);
  len = ry_index - start_index;
  tmp = msg.substr(start_index, len);
  double ry = stod(tmp);

  start_index = ry_index + 1;
  tmp = msg.substr(start_index);
  double rz = stod(tmp);

  RCLCPP_INFO(logger_, "arm pose(%f,%f,%f,%f,%f,%f)", x, y, z, rx, ry, rz);
  pose.push_back(x);
  pose.push_back(y);
  pose.push_back(z);
  pose.push_back(rx);
  pose.push_back(ry);
  pose.push_back(rz);
}

void AMRDaemonService::generate_pose(double& x, double& y, double& z, geometry_msgs::msg::PoseStamped& pose)
{
  pose.header.stamp = clock.now();
  pose.header.frame_id = "map";

  pose.pose.position.x = x;
  pose.pose.position.y = y;
  pose.pose.position.z = 0;

  tf2::Quaternion quat;
  quat.setRPY(0, 0, z);
  pose.pose.orientation.x = quat.x();
  pose.pose.orientation.y = quat.y();
  pose.pose.orientation.z = quat.z();
  pose.pose.orientation.w = quat.w();
}

uint8_t AMRDaemonService::get_mode(string& msg)
{
  //msg = api_id + "," + mode
  std::string tmp;
  size_t api_id_index = msg.find(SOCKET_MSG_BODY_SEPARATOR);
  size_t start_index = api_id_index + 1;
  tmp = msg.substr(start_index);
  uint8_t mode = stoi(tmp);
  RCLCPP_INFO(logger_, "get mode= %d", mode);
  return mode;
}

double AMRDaemonService::get_angle_or_linear_odom(string& msg)
{
  //msg = api_id + "," + angle/linear_odom
  std::string tmp;
  size_t api_id_index = msg.find(SOCKET_MSG_BODY_SEPARATOR);
  size_t start_index = api_id_index + 1;
  tmp = msg.substr(start_index);
  double val = stod(tmp);
  RCLCPP_INFO(logger_, "get angle or linear_odom = %f", val);
  return val;
}

void AMRDaemonService::get_virtual_path_info(
  string& msg, uint32_t& waypoint_id, vector<uint32_t>& adjacent_waypoints)
{
  //msg = api_id + "," + "waypoint_id" + "," + "adjacent_waypoint1" + "," + "adjacent_waypoint2" + ...
  std::string tmp;
  size_t start_index = 0;
  size_t current_index = msg.find(SOCKET_MSG_BODY_SEPARATOR);
  uint8_t separator_count = 0;
  while (current_index != string::npos) {
    separator_count++;
    if (separator_count == 2) {
      if (current_index > start_index) {
        uint16_t len = current_index - start_index;
        tmp = msg.substr(start_index, len);
        waypoint_id = stoi(tmp);
      }

    }
    if (separator_count > 2) {
      if (current_index > start_index) {
        uint16_t len = current_index - start_index;
        tmp = msg.substr(start_index, len);
        adjacent_waypoints.push_back(stoi(tmp));
      }
    }
    start_index = current_index + 1;
    current_index = msg.find(SOCKET_MSG_BODY_SEPARATOR, start_index);
  }
  if (start_index != msg.size()) {
    tmp = msg.substr(start_index);
    adjacent_waypoints.push_back(stoi(tmp));
  }

  string print_pose_str = "";
  uint32_t info_len = adjacent_waypoints.size();
  for (uint32_t i = 0; i < info_len; i++) {
    print_pose_str.append(to_string(adjacent_waypoints[i]));
    print_pose_str.append(SOCKET_MSG_BODY_SEPARATOR);
  }
  RCLCPP_INFO(logger_, "virtual path = %s", print_pose_str.c_str());
}

uint8_t AMRDaemonService::get_id(string& msg)
{
  //msg = api_id + "," + *_id
  size_t api_id_index = msg.find(SOCKET_MSG_BODY_SEPARATOR);
  size_t start_index = api_id_index + 1;
  string tmp = msg.substr(start_index);
  uint8_t result = stoi(tmp);
  RCLCPP_INFO(logger_, "id = %d", result);
  return result;
}

} //namespace amr_daemon

using namespace std;
int32_t main(int32_t argc, char **argv) {
  rclcpp::init(argc, argv);
  amr_daemon::AMRDaemonService server;
  server.init_socket();
  server.init_socket_daemon();
  (server.executor_)->spin();
  rclcpp::shutdown();
  return 0;
}
