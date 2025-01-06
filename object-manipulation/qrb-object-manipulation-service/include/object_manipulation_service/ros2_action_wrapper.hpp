// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef RV_ACTION_WRAPPER_ROS2_H
#define RV_ACTION_WRAPPER_ROS2_H
#include "object_manipulation_service/ros2_action_policy.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

namespace rv_action_wrapper {

template <typename Action, typename Alg,
          template <typename, typename> class ActionPolicy = rvActionPolicy>
class Ros2ActionWrapper{
 public:
  using Policy = ActionPolicy<Action, Alg>;
  Ros2ActionWrapper(const std::shared_ptr<rclcpp::Node>& node, const std::string& action_name, Alg* alg,
                    const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
      : node_(node), action_name_(action_name) {
    using namespace std::placeholders;
    this->action_server_ = rclcpp_action::create_server<Action>(
        node_->get_node_base_interface(), node_->get_node_clock_interface(),
        node_->get_node_logging_interface(),
        node_->get_node_waitables_interface(), action_name_,
        std::bind(&Policy::handle_goal, node_.get(), alg, _1, _2),
        std::bind(&Policy::handle_cancel, node_.get(), alg, _1),
        std::bind(&Policy::handle_accepted, node_.get(), alg, _1));
    // policy_ = std::makenode_shared<Policy>(node_);
  }

 private:
  const std::string action_name_;
  std::shared_ptr<rclcpp::Node> node_;
  typename rclcpp_action::Server<Action>::SharedPtr action_server_;
  // std::shared_ptr<Policy> policy_;
};

}  // namespace rv_action_wrapper

#endif
