/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef AMR_CONTROLLER_AUTO_MAPPER_ACTION_CLIENT
#define AMR_CONTROLLER_AUTO_MAPPER_ACTION_CLIENT

#include "rclcpp_action/rclcpp_action.hpp"
#include "amr_interfaces/action/ae.hpp"
#include "amr_state_machine.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include <memory>

using AE = amr_interfaces::action::AE;
using GoalHandleAE = rclcpp_action::ClientGoalHandle<AE>;
using Pose = geometry_msgs::msg::PoseStamped;

namespace amr_controller
{
class AMRStateMachine;

class AutoMapperActionClient : public rclcpp::Node
{
private:
  rclcpp_action::Client<AE>::SharedPtr client_ptr_;
  std::shared_ptr<AMRStateMachine> state_machine_;

  void create_client();
  void send_goal();
  void goal_response_callback(std::shared_future<GoalHandleAE::SharedPtr> future);
  void feedback_callback(GoalHandleAE::SharedPtr,
    const std::shared_ptr<const AE::Feedback> feedback);
  void result_callback(const GoalHandleAE::WrappedResult & result);

public:
  AutoMapperActionClient(
      std::shared_ptr<AMRStateMachine> & state_machine,
	  const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~AutoMapperActionClient();
  void start_ae();
  void cancel_goal();

};

}

#endif