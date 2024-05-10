/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

 #ifndef AMR_DAEMON_CMD_ACTION_CLIENT_NODE_HPP_
#define AMR_DAEMON_CMD_ACTION_CLIENT_NODE_HPP_

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "amr_interfaces/action/cmd.hpp"
#include "amr_daemon/amr_daemon_params.hpp"


using CmdAction = amr_interfaces::action::Cmd;
using GoalHandleCmdAction = rclcpp_action::ClientGoalHandle<CmdAction>;
using Pose = geometry_msgs::msg::PoseStamped;
using Path = nav_msgs::msg::Path;

namespace amr_daemon
{

class CmdActionClientNode : public rclcpp::Node
{
  public:
    CmdActionClientNode();
    ~CmdActionClientNode();

    void register_commond_status_callback(command_status_completed_func_t cb);
    void register_amr_motion_path_callback(motion_pose_changed_func_t cb);
    void register_send_cmd_result_callback(command_status_completed_func_t cb);
    void handle_command(uint64_t request_id, uint8_t command_id, Pose& pose, Path& path);

  private:
    rclcpp_action::Client<CmdAction>::SharedPtr client_ptr_;
    rclcpp_action::Client<CmdAction>::SendGoalOptions send_goal_option_ptr_;
    command_status_completed_func_t amr_cmd_status_cb_ = nullptr;
    command_status_completed_func_t send_cmd_result_cb_ = nullptr;
    motion_pose_changed_func_t amr_pose_cb_ = nullptr;
    uint8_t current_cmd_;
    uint64_t current_request_id_;

    std::map<rclcpp_action::GoalUUID, uint64_t> request_id_map_;
    std::map<rclcpp_action::GoalUUID, uint8_t> cmd_id_map_;


    void init_client();
    bool wait_for_service();
    void goal_response_callback(std::shared_future<GoalHandleCmdAction::SharedPtr> future);
    void feedback_callback(GoalHandleCmdAction::SharedPtr,
      const std::shared_ptr<const CmdAction::Feedback> feedback);
    void result_callback(const GoalHandleCmdAction::WrappedResult & result);

};

}

#endif  // AMR_DAEMON_CMD_ACTION_CLIENT_NODE_HPP_