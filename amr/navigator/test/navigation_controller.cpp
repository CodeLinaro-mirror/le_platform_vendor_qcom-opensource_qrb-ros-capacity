/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include <thread>
#include <iostream>
#include <chrono>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

#include "amr_interfaces/msg/exception.hpp"
#include "nav2_msgs/action/follow_path.hpp"
#include "navigator_interfaces/srv/me.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"

#include "std_msgs/msg/int16.hpp"
#include <vector>

#include "tf2/LinearMath/Quaternion.h"
#include "tf2_ros/transform_broadcaster.h"
#include "geometry_msgs/msg/transform_stamped.hpp"

// 1. exception publisher
using Exception = amr_interfaces::msg::Exception;

// 2. follow path action client
using FollowPath = nav2_msgs::action::FollowPath;
using GoalHandleFollow = rclcpp_action::ClientGoalHandle<FollowPath>;

// 3. navigation action client
using Navigate = nav2_msgs::action::NavigateToPose;
using GoalHandleNavigate = rclcpp_action::ClientGoalHandle<Navigate>;

// 4. me service client
using ME = navigator_interfaces::srv::ME;

// 5. tf publisher

// test case
// test cmd: ros2 topic pub --once /navigation_test std_msgs/msg/Int16 "{data: 11}"
const int case_FollowPath = 1;
const int case_FollowPath_request_start = 11;
const int case_FollowPath_request_stop = 12;

const int case_Navigation = 2;
const int case_Navigation_request_start = 21;
const int case_Navigation_request_stop = 22;

const int case_Exception = 3;
const int case_Exception_send_exception = 31;
const int case_Exception_send_normal = 32;

const int case_ME = 4;
const int case_ME_add_narrow_area = 41;
const int case_ME_add_narrow_point = 42;
const int case_ME_add_current_point = 43;
const int case_ME_delete_narrow_area_with_index = 44;
const int case_ME_delete_all_narrow_area = 45;
const int case_ME_delete_one_point = 46;
const int case_ME_delete_current_point = 47;
const int case_ME_delete_points_with_index = 48;

const int case_TF = 5;
const int case_TF_update_pose = 51;
const int case_TF_update_to_end_pose = 52;

int pose_update_index_ = 0;

using namespace std::chrono_literals;
class Test : public rclcpp::Node
{
public:
  explicit Test(const rclcpp::NodeOptions & options)
  : Node("amr_navigation_test", options)
  {
      using namespace std::placeholders;

    // follow_path action client:
    this->follow_client_ = rclcpp_action::create_client<FollowPath>(
      this, "follow_path_action");

    // navigation action client
    this->navigation_client_ = rclcpp_action::create_client<Navigate>(
      this, "navigation_action");

    // exception publisher
    exception_pub_ = this->create_publisher<Exception>("exception", 10);

    // me service client
    me_client_ = this->create_client<ME>("me_service");

    // tf broadcast
    tf_broadcaster_ =
      std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    // test node subscription, receive msg from cmd
    // test cmd as: ros2 topic pub --once /navigation_test std_msgs/msg/Int16 "{data: 11}"
      test_sub_ = this->create_subscription<std_msgs::msg::Int16>(
	      "navigation_test", 10, std::bind(&Test::test_callback, this, _1));

    RCLCPP_INFO(this->get_logger(), "navigation_test node create");
  }

private:
  rclcpp::Publisher<Exception>::SharedPtr exception_pub_;
  rclcpp_action::Client<FollowPath>::SharedPtr follow_client_;
  rclcpp_action::Client<Navigate>::SharedPtr navigation_client_;
  rclcpp::Client<ME>::SharedPtr me_client_;
  rclcpp::Subscription<std_msgs::msg::Int16>::SharedPtr test_sub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  std::shared_ptr<GoalHandleFollow> follow_client_global_handle_;
  std::shared_ptr<GoalHandleNavigate> navigation_client_global_handle_;

  void test_callback(const std_msgs::msg::Int16::SharedPtr msg)
  {
    RCLCPP_INFO(this->get_logger(), "navigation_test receive topic");

    int case_index = msg->data / 10;

    switch (case_index) {
      case case_FollowPath:
        send_follow_path_test(msg->data);
        break;
      case case_Navigation:
        send_navigation_test(msg->data);
        break;
      case case_Exception:
        send_exception_test(msg->data);
        break;
      case case_ME:
        send_me_test(msg->data);
        break;
      case case_TF:
        send_TF_test(msg->data);
        break;
      default:
            break;
    }
  }

  // const int case_FollowPath = 1;
  // const int case_FollowPath_request_start = 11;
  // const int case_FollowPath_request_stop = 12;
  void send_follow_path_test(int case_)
  {
    RCLCPP_INFO(this->get_logger(), "send_follow_path_test case:%d", case_);
      using namespace std::placeholders;

    if (!this->follow_client_->wait_for_action_server()) {
      RCLCPP_ERROR(this->get_logger(), "follow path action server not available after waiting");
      //rclcpp::shutdown();
    }

    if (case_ == case_FollowPath_request_start) {
      auto goal_msg = FollowPath::Goal();

      geometry_msgs::msg::PoseStamped pose1;
      pose1.pose.position.x = 1;
      pose1.pose.position.y = 1;
      pose1.pose.position.z = 0;
      pose1.pose.orientation.x = 0;
      pose1.pose.orientation.y = 0;
      pose1.pose.orientation.z = 0;
      pose1.pose.orientation.w = 0;

      geometry_msgs::msg::PoseStamped pose2;
      pose2.pose.position.x = 100;
      pose2.pose.position.y = 100;
      pose2.pose.position.z = 0;
      pose2.pose.orientation.x = 0;
      pose2.pose.orientation.y = 0;
      pose2.pose.orientation.z = 0;
      pose2.pose.orientation.w = 0;

      (goal_msg.path.poses).push_back(pose1);
      (goal_msg.path.poses).push_back(pose2);

      RCLCPP_INFO(this->get_logger(), "Sending follow path goal");

      auto send_goal_options = rclcpp_action::Client<FollowPath>::SendGoalOptions();
      send_goal_options.goal_response_callback =
        std::bind(&Test::follow_goal_response_callback, this, _1);
      send_goal_options.feedback_callback =
        std::bind(&Test::follow_feedback_callback, this, _1, _2);
      send_goal_options.result_callback =
        std::bind(&Test::follow_result_callback, this, _1);

      this->follow_client_->async_send_goal(goal_msg, send_goal_options);
    
    } else if (case_ == case_FollowPath_request_stop) {
      if (follow_client_global_handle_ != nullptr) {

        RCLCPP_INFO(this->get_logger(), "cancel follow path goal");

        auto future_cancel = follow_client_->async_cancel_goal(follow_client_global_handle_);

        rclcpp::spin_until_future_complete(
            this->get_node_base_interface(), future_cancel, std::chrono::seconds(5));
        auto cancel_response = future_cancel.get();

        using CancelActionResponse =
            nav2_msgs::action::FollowPath::Impl::CancelGoalService::Response;
        if (CancelActionResponse::ERROR_NONE != cancel_response->return_code) {
          RCLCPP_INFO(this->get_logger(), "Cancel request did not succeed");
        }
      }
    }
  }

  // const int case_Navigation = 2;
  // const int case_Navigation_request_start = 21;
  // const int case_Navigation_request_stop = 22;
  void send_navigation_test(int case_)// start_navigation:1, stop_navigation:2
  {
    RCLCPP_INFO(this->get_logger(), "send_navigation_test case:%d", case_);
      using namespace std::placeholders;
    if (!this->navigation_client_->wait_for_action_server()) {
      RCLCPP_ERROR(this->get_logger(), "navigation action server not available after waiting");
      //rclcpp::shutdown();
    }

    if (case_ == case_Navigation_request_start) {
      auto goal_msg = Navigate::Goal();
      geometry_msgs::msg::PoseStamped pose;
      pose.pose.position.x = 110;  // radar + robot center
        pose.pose.position.y = 0;
        pose.pose.position.z = 0;
      pose.pose.orientation.x = 0;
      pose.pose.orientation.y = 0;
      pose.pose.orientation.z = 0;
      pose.pose.orientation.w = 0;

      goal_msg.pose = pose;

      RCLCPP_INFO(this->get_logger(), "Sending navigation goal");

      auto send_goal_options = rclcpp_action::Client<Navigate>::SendGoalOptions();
      send_goal_options.goal_response_callback =
        std::bind(&Test::navigation_goal_response_callback, this, _1);
      send_goal_options.feedback_callback =
        std::bind(&Test::navigation_feedback_callback, this, _1, _2);
      send_goal_options.result_callback =
        std::bind(&Test::navigation_result_callback, this, _1);
      this->navigation_client_->async_send_goal(goal_msg, send_goal_options);
    } else if (case_ == case_Navigation_request_stop) {
      if (navigation_client_global_handle_ != nullptr) {
        RCLCPP_INFO(this->get_logger(), "cancle navigation goal");
        auto future_cancel =
          navigation_client_->async_cancel_goal(navigation_client_global_handle_);
        rclcpp::spin_until_future_complete(
          this->get_node_base_interface(), future_cancel, std::chrono::seconds(5));
        auto cancel_response = future_cancel.get();
        using CancelActionResponse =
          nav2_msgs::action::NavigateToPose::Impl::CancelGoalService::Response;
        if (CancelActionResponse::ERROR_NONE != cancel_response->return_code) {
          RCLCPP_INFO(this->get_logger(), "Cancel request did not succeed");
        }
      }
    }
  }

  // const int case_Exception = 3;
  // int case_Exception_send_exception = 31;
  // int case_Exception_send_normal = 32;
  void send_exception_test(int case_)
  {
    RCLCPP_INFO(this->get_logger(), "send_exception_test case:%d", case_);
    if (case_ == case_Exception_send_exception) {
      RCLCPP_INFO(this->get_logger(), "send_exception exception");
        auto msg = std::make_unique<Exception>();
        msg->amr_exception = true;
        exception_pub_->publish(std::move(msg));
    } else if (case_ == case_Exception_send_normal) {
      RCLCPP_INFO(this->get_logger(), "send_exception normal");
        auto msg = std::make_unique<Exception>();
        msg->amr_exception = false;
        exception_pub_->publish(std::move(msg));
    }
  }

  // const int case_ME = 4;
  // int case_ME_add_narrow_area = 41;
  // int case_ME_add_narrow_point = 42;
  // int case_ME_add_current_point = 43;
  // int case_ME_delete_narrow_area_with_index = 44;
  // int case_ME_delete_all_narrow_area = 45;
  // int case_ME_delete_one_point = 46;
  // int case_ME_delete_points_with_index = 47;
  void send_me_test(int case_)
  {
      using namespace std::placeholders;
    RCLCPP_INFO(this->get_logger(), "send_me_test case_:%d", case_);

    auto request = std::make_shared<ME::Request>();

    if (case_ == case_ME_add_narrow_area) {
      request->request_id = 1;
      request->narrow_area_point1_x = 0;
      request->narrow_area_point1_y = 0;
      request->narrow_area_point2_x = 10;
      request->narrow_area_point2_y = 0;
      request->narrow_area_point3_x = 10;
      request->narrow_area_point3_y = 20;
      request->narrow_area_point4_x = 0;
      request->narrow_area_point4_y = 20;

    } else if (case_ == case_ME_add_narrow_point) {
      request->request_id = 4;
      request->marked_point_x = 10;
      request->marked_point_y = 20;
      request->marked_point_angle = 0;
    } else if (case_ == case_ME_add_current_point) {
      request->request_id = 4;
      request->marked_point_x = 0;
      request->marked_point_y = 0;
      request->marked_point_angle = 0;
    } else if (case_ == case_ME_delete_narrow_area_with_index) {
      request->request_id = 2;
      request->delete_area_index =1;
    } else if (case_ == case_ME_delete_all_narrow_area) {
      request->request_id = 3;
    } else if (case_ == case_ME_delete_one_point) {
      request->request_id = 5;
      request->marked_point_x = 10;
      request->marked_point_y = 20;
      request->marked_point_angle = 0;
    } else if (case_ == case_ME_delete_current_point) {
      request->request_id = 5;
      request->marked_point_x = 0;
      request->marked_point_y = 0;
      request->marked_point_angle = 0;
    } else if (case_ == case_ME_delete_points_with_index) {
      request->request_id = 6;
      request->delete_area_index =1;
    } else {
      RCLCPP_ERROR(this->get_logger(), "ME error test case");
      return;
    }

    if (!this->me_client_->wait_for_service()) {
      RCLCPP_ERROR(this->get_logger(), "ME service not available after waiting");
    }

    auto response_received_callback = [this](rclcpp::Client<ME>::SharedFuture future)
      {
        auto result_value = future.get();
        if (result_value) {
          RCLCPP_INFO(this->get_logger(),
            "ME service return result value: %d", result_value->result);
        } else {
          RCLCPP_ERROR(this->get_logger(), "ME service not return result value");
        }
      };
    auto result = me_client_->async_send_request(request, response_received_callback);
  }

  // const int case_TF = 5;
  // int case_TF_update_pose = 51;
  // int case_TF_update_to_end_pose = 52; 
  void send_TF_test(int case_) {
    RCLCPP_INFO(this->get_logger(), "send_TF_test case_:%d", case_);

    geometry_msgs::msg::TransformStamped t;

    // Read message content and assign it to
    // corresponding tf variables

    tf2::Quaternion q;
    q.setRPY(0.0f, 0.0f, 0.0f); // yaw, pitch, roll
    
    t.transform.rotation.x = q.x();
    t.transform.rotation.y = q.y();
    t.transform.rotation.z = q.z();
    t.transform.rotation.w = q.w();

    if (case_ == case_TF_update_pose) {
      // Turtle only exists in 2D, thus we get x and y translation
      // coordinates from the message and set the z coordinate to 0
      pose_update_index_++;
      t.transform.translation.x = 10.0 * pose_update_index_;
      t.transform.translation.y = 0.0 ;
      t.transform.translation.z = 0.0;
      if (pose_update_index_ == 10) {
        pose_update_index_ =0;
      }
    } else if (case_ == case_TF_update_to_end_pose) {
      pose_update_index_ = 0;
      t.transform.translation.x = 100;
      t.transform.translation.y = 0.0;
      t.transform.translation.z = 0.0;
    }

    t.header.stamp = this->get_clock()->now();
    t.header.frame_id = "map";
    t.child_frame_id = "radar";

    RCLCPP_INFO(this->get_logger(), "send_TF_test:(%d, %s)",
                t.header.stamp, t.header.frame_id.c_str());

    // Send the transformation
    tf_broadcaster_->sendTransform(t);
  }

  void follow_goal_response_callback(const GoalHandleFollow::SharedPtr & goal_handle)
  {
    if (!goal_handle) {
      RCLCPP_ERROR(this->get_logger(), "Goal was rejected by server");
      follow_client_global_handle_ = nullptr;
    } else {
      RCLCPP_INFO(this->get_logger(), "Follow path goal accepted by server, waiting for result");
      follow_client_global_handle_ = goal_handle;
    }
  }

  void follow_feedback_callback(
    GoalHandleFollow::SharedPtr,
    const std::shared_ptr<const FollowPath::Feedback> feedback)
  {
      RCLCPP_INFO(this->get_logger(), "Follow path receive feedback");
  }

  void follow_result_callback(const GoalHandleFollow::WrappedResult & result)
  {
    switch (result.code) {
      case rclcpp_action::ResultCode::SUCCEEDED:
        RCLCPP_INFO(this->get_logger(), "Follow path goal was succeeded");
        break;
      case rclcpp_action::ResultCode::ABORTED:
        RCLCPP_ERROR(this->get_logger(), "Follow path goal was aborted");
        break;
      case rclcpp_action::ResultCode::CANCELED:
        RCLCPP_ERROR(this->get_logger(), "Follow path goal was canceled");
        break;
      default:
        RCLCPP_ERROR(this->get_logger(), "Follow path goal unknown result code");
        break;
    }
    follow_client_global_handle_ = nullptr;
  }

  void navigation_goal_response_callback(const GoalHandleNavigate::SharedPtr & goal_handle)
  {
    if (!goal_handle) {
      RCLCPP_ERROR(this->get_logger(), "Navigation was rejected by server");
      navigation_client_global_handle_ = nullptr;
    } else {
      RCLCPP_INFO(this->get_logger(), "Navigation goal accepted by server, waiting for result");
      navigation_client_global_handle_ = goal_handle;
    }
  }

  void navigation_feedback_callback(
    GoalHandleNavigate::SharedPtr,
    const std::shared_ptr<const Navigate::Feedback> feedback)
  {
      RCLCPP_INFO(this->get_logger(), "Navigation receive feedback");
  }

  void navigation_result_callback(const GoalHandleNavigate::WrappedResult & result)
  {
    RCLCPP_INFO(this->get_logger(), "navigation_result_callback");
    switch (result.code) {
      case rclcpp_action::ResultCode::SUCCEEDED:
        RCLCPP_INFO(this->get_logger(), "Goal was succeeded");
        break;
      case rclcpp_action::ResultCode::ABORTED:
        RCLCPP_ERROR(this->get_logger(), "Goal was aborted");
        break;
      case rclcpp_action::ResultCode::CANCELED:
        RCLCPP_ERROR(this->get_logger(), "Goal was canceled");
        break;
      default:
        RCLCPP_ERROR(this->get_logger(), "Unknown result code");
        break;
    }
    navigation_client_global_handle_ = nullptr; 
  }
};

int main(int argc, char* argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::executors::SingleThreadedExecutor executor;
  rclcpp::NodeOptions options;
  auto node = std::make_shared<Test>(options);
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}