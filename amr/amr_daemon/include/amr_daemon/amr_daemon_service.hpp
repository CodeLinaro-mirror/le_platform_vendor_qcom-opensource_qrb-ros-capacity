/*
 * Changes from Qualcomm Innovation Center are provided under the following license:
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef AMR_DAEMON_AMR_DAEMON_SERVICE_HPP_
#define AMR_DAEMON_AMR_DAEMON_SERVICE_HPP_

#include <mutex>
#include <string.h>
#include <map>
#include <condition_variable>
#include <pthread.h>

#include "rclcpp/rclcpp.hpp"
#include "amr_daemon/amr_daemon_params.hpp"
#include "amr_daemon/api_service_client_node.hpp"
#include "amr_daemon/amr_status_subscriber_node.hpp"
#include "amr_daemon/cmd_action_client_node.hpp"
#include "amr_daemon/sub_cmd_service_client_node.hpp"
#include "amr_daemon/marking_system_service_client.hpp"
#include "amr_daemon/position_mode_service_client.hpp"
#include "amr_daemon/virtual_path_service_client.hpp"
#include "amr_daemon/arm_service_client.hpp"

#define CLIENT_SOCKET_PATH "/tmp/client.sock"
#define SERVER_SOCKET_PATH "/tmp/server.sock"
#define SOCKET_MSG_SIZE_MAX 1024
#define SOCKET_MSG_BODY_SIZE_MAX 1000
#define SOCKET_MSG_SEPARATOR ":"
#define SOCKET_MSG_BODY_SEPARATOR ","
#define SOCKET_MSG_SEPARATOR_ID_INDEX 0;
#define SOCKET_MSG_SEPARATOR_LENGTH_INDEX 1;
#define SOCKET_MSG_SEPARATOR_BODY_INDEX 2;

using namespace std;

namespace amr_daemon
{
/**
 * @class amr_daemon::AMRDaemonService
 * @desc The AMRDaemonService create an socket link to receive requests to
 * control the AMR.
 */
class AMRDaemonService
{
public:

  /**
   * @desc A constructor for AMRDaemonService
   */
  explicit AMRDaemonService();

  /**
   * @desc A destructor for AMRDaemonService
   */
  ~AMRDaemonService();

    /**
   * @desc init socket
   * @param buf message
   */
  void init_socket();

  void init_socket_daemon();

  std::shared_ptr<rclcpp::executors::MultiThreadedExecutor> executor_;

private:

  // SERVICE API METHOD
  // =============================================================================================

  /**
   * @desc Init ros nodes, this nodes communicate AMR controler,
   */
  void init_nodes();

  /**
   * @desc Initialize AMR, AMR controler starts working,
   * If the socket message api_id is amr_daemon::APIID::InitAMR, the method is called.
   * @param request_id Request id
   */
  void int_amr(uint64_t request_id);

  /**
   * @desc Set the path that is used by follow path navigation
   * If the socket message api_id is amr_daemon::APIID::ReleaseAMR, the method is called.
   * @param request_id Request id
   */
  void release_amr(uint64_t request_id);

  /**
   * @desc Set developer mode
   * If the socket message api_id is amr_daemon::APIID::EnableDeveloperMode, the method is called.
   * @param enable ture means eanble devloper mode
   */
  void set_developer_mode(bool enable);

  void me_completed(uint64_t request_id);

  void add_marked_narrow_area(uint64_t request_id, narrow_area& area);

  void add_marked_point(uint64_t request_id, point_2d& point);

  void get_marked_narrow_area_list(uint64_t request_id);

  void get_marked_point_list(uint64_t request_id, uint32_t id);

  void delete_marked_narrow_area(uint64_t request_id, uint32_t id);

  void delete_marked_point(uint64_t request_id, point_2d& point);

  void change_mode(uint64_t request_id, uint8_t mode);

  void adjust_angle(uint64_t request_id, double angle);

  void adjust_linear_odom(uint64_t request_id, double odom);

  void check_anchor_point(uint64_t request_id);

  void add_waypoint(uint64_t request_id, point_2d& point);
  void remove_waypoint(uint64_t request_id, uint32_t id);
  void get_waypoint_id_list(uint64_t request_id);
  void get_waypoint(uint64_t request_id, uint32_t id);
  void add_virtual_path(
       uint64_t request_id, uint32_t id, vector<uint32_t>& waypoints);
  void remove_virtual_path(
       uint64_t request_id, uint32_t id, vector<uint32_t>& waypoints);
  void get_virtual_path(uint64_t request_id, uint32_t id);
  void add_target_waypoint(uint64_t request_id, point_2d& point);
  void record_compensated_position(uint64_t request_id, uint32_t id);
  void remove_compensated_position(uint64_t request_id, uint32_t id);
  void get_compensated_position_list(uint64_t request_id);
  void compensate_position(uint64_t request_id, uint32_t id);
  void get_arm_mode(uint64_t request_id);
  void set_arm_mode(uint64_t request_id, uint8_t mode);
  void move_arm_tcp_pose(uint64_t request_id, vector<double>& pose);
  void get_arm_tcp_pose(uint64_t request_id);
  void arm_target_reachable(uint64_t request_id, vector<double>& pose);

  /**
   * @desc Send command to AMR controller
   * If the socket message api_id is amr_daemon::APIID::SendCmd, the method is called.
   * @param request_id Request id
   * @param cmd_id Reference to amr_daemon::Command
   * @param pose P2P goal pose when command is P2PNav, null for other command
   * @param path Follow path data when command is FollowPath, null for other command
   */
  void handle_command(uint64_t request_id,
                      uint8_t cmd_id,
                      geometry_msgs::msg::PoseStamped& pose,
                      nav_msgs::msg::Path& path);

  /**
   * @desc Send sub command to AMR controller
   * If the socket message api_id is amr_daemon::APIID::SendSubCmd, the method is called.
   * @param request_id Request id
   * @param sub_cmd_id Reference to amr_daemon::SubCommand
   */
  void handle_sub_cmd(uint64_t request_id, uint8_t sub_cmd_id);

  /**
   * @desc Register command completed callback function
   * If the socket message api_id is amr_daemon::APIID::RegisterCommandStatusCB, the method is called.
   */
  void register_command_status_cb();

  /**
   * @desc Register AMR status changed callback function
   * If the socket message api_id is amr_daemon::APIID::RegisterAMRStatusCB, the method is called.
   */
  void register_amr_status_cb();

  /**
   * @desc Register motion path callback to get pose of path
   * If the socket message api_id is amr_daemon::APIID::RegisterAMRMotionPathCB, the method is called.
   */
  void register_amr_motion_pose_cb();

  void register_send_cmd_result_cb();

  /**
   * @desc Get the current pose of AMR
   * If the socket message api_id is amr_daemon::APIID::GetAMRPose, the method is called.
   * @param request_id Request id
   */
  void get_amr_pose(uint64_t request_id);

  /**
   * @desc Get map information
   * If the socket message api_id is amr_daemon::APIID::GetMap, the method is called.
   * @param request_id Request id
   */
  void get_amr_map(uint64_t request_id);

  /**
   * @desc Get the status of AMR
   * If the socket message api_id is amr_daemon::APIID::GetAMRStatus, the method is called.
   * @param request_id Request id
   */
  void get_amr_status_info(uint64_t request_id);


  // API RESULT AND CALLBACK
  // =============================================================================================
  /**
   * @desc Send AMR pose information to client.
   * @param request_id Request id
   * @param pose pose information
   */
  void send_amr_pose(
         uint64_t request_id,
         uint8_t api_id,
         const geometry_msgs::msg::PoseStamped & pose);

  /**
   * @desc Send AMR map information to client.
   * @param request_id Request id
   * @param map map information
   */
  void send_amr_map(uint64_t request_id, const nav_msgs::msg::OccupancyGrid & map);

  /**
   * @desc Send AMR status information to client.
   * @param request_id Request id
   * @param msg AmrStatus information
   */
  void send_status_info(
    uint64_t request_id, uint8_t api_id, const amr_interfaces::msg::AMRStatus& info);

  /**
   * @desc Send AMR command complete status to client.
   * @param request_id Request id
   * @param cmd_id Reference to amr_daemon::Command
   * @param true If AMR command is completely successful
   */
  void send_cmd_status(
    uint64_t request_id, uint8_t api_id, uint8_t cmd_id, bool result);

  void send_cmd_result(uint64_t request_id, uint8_t api_id, bool result);

  void send_sub_cmd_result(uint64_t request_id, APIID api_id, bool result);
  /**
   * @desc Send AMR API result to client.
   * @param request_id Request id
   * @param result If AMR API is completely successful
   */
  void send_api_result(uint64_t request_id, APIID api_id, bool result);

  void send_api_result(uint64_t request_id, APIID api_id, uint32_t result);

  void send_marked_info_result(uint64_t request_id, APIID api_id, int8_t result);

  void send_id_list_result(
       uint64_t request_id, APIID api_id, bool result, vector<uint32_t>& list);

  void send_waypoint_result(
       uint64_t request_id, APIID api_id, bool result, point_2d& point);

  void send_virtual_path_result(
       uint64_t request_id, APIID api_id, bool result, vector<uint32_t>& adjacent_waypoints);

  void send_amr_status_info(
       uint64_t request_id, const amr_interfaces::msg::AMRStatus & info);

  void send_narrow_area_result(
       uint64_t request_id, APIID api_id, bool result, vector<double>& area);

  void send_marked_point_result(
       uint64_t request_id, APIID api_id, bool result, vector<point_2d>& points);
  void send_arm_pose_result(
       uint64_t request_id, APIID api_id, bool result, vector<double>& pose);

  /**
   * @desc Send message to client
   * @param id Request id
   * @param msg_body message
   */
  void send_socket_msg(uint64_t id, const char* msg_body);

  /**
   * @desc Receive message from client
   */
  void receive_socket_msg();

  /**
   * @desc Parse the socket message
   * @param buf message
   */
  void parse_socket_msg_to_api(uint64_t api_request_id, string& msg);

  uint8_t get_api_id(string& msg);
  uint8_t get_cmd(string& msg);
  uint8_t get_sub_cmd(string& msg);
  bool get_developer_mode_param(string& msg);
  void get_path(string& msg, nav_msgs::msg::Path& path);
  void get_pose(string& msg, geometry_msgs::msg::PoseStamped& pose);
  uint8_t get_narrow_area_id(string& msg);
  void get_marked_narrow_area(string& msg, narrow_area& area);
  void get_point(string& msg, point_2d& point);
  void generate_pose(
       double& x, double& y, double& z, geometry_msgs::msg::PoseStamped& pose);
  uint8_t get_mode(string& msg);
  double get_angle_or_linear_odom(string& msg);
  void get_virtual_path_info(
       string& msg, uint32_t& waypoint_id, vector<uint32_t>& adjacent_waypoints);
  uint8_t get_id(string& msg);
  void get_arm_pose(string& msg, vector<double>& pose);

  void release_socket();
  void reinitialize_socket();
  void wait();
  void notify_socket_reinitialize();

  int socket_server_fd_;
  int socket_client_fd_;
  std::mutex request_mutex_;
  uint64_t api_requst_id_ = 0;
  std::shared_ptr<std::thread> thread_;
  std::shared_ptr<std::thread> daemon_thread_;
  bool socket_disconnection_;

  amr_daemon::motion_pose_changed_func_t motion_pose_changed_callback_;
  amr_daemon::command_status_completed_func_t cmd_status_completed_callback_;
  amr_daemon::amr_status_changed_func_t amr_status_changed_callback_;
  amr_daemon::command_status_completed_func_t send_cmd_result_callback_;

  std::shared_ptr<ApiServiceClientNode> api_service_client_node_;
  std::shared_ptr<AMRStatusSubscriberNode> amr_status_subscribe_node_;
  std::shared_ptr<CmdActionClientNode> cmd_action_client_node_;
  std::shared_ptr<SubCmdServiceClientNode> sub_cmd_service_client_node_;
  std::shared_ptr<MarkingSystemServiceClient> marking_system_service_client_;
  std::shared_ptr<PositionModeServiceClient> position_mode_service_client_;
  std::shared_ptr<VirtualPathServiceClient> virtual_path_service_client_;
  std::shared_ptr<ArmServiceClient> arm_service_client_;

  const uint64_t bool_size_ = 1;
  const uint64_t request_id_size_ = sizeof(uint64_t);
  const uint64_t float_size_ = sizeof(float);
  const uint64_t double_size_ = sizeof(double);
  rclcpp::Clock clock{RCL_ROS_TIME};
  std::mutex socket_mtx_;
  std::condition_variable cv_;
  rclcpp::Logger logger_{ rclcpp::get_logger("amr_daemon_service") };
};

}

#endif  // AMR_DAEMON_AMR_DAEMON_SERVICE_HPP_
