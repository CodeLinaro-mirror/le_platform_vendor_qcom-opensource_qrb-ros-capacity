/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include <thread>
#include <iostream>
#include <chrono>
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "amr_interfaces/srv/api.hpp"
#include "amr_interfaces/srv/sub_cmd.hpp"
#include "amr_interfaces/action/cmd.hpp"
#include "amr_interfaces/msg/amr_status.hpp"
#include "amr_interfaces/msg/battery_info.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "amr_interfaces/msg/exception.hpp"
#include "nav_msgs/msg/path.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav2_msgs/action/follow_path.hpp"
#include "amr_interfaces/action/ae.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "std_msgs/msg/int16.hpp"
#include <vector>

using Cmd = amr_interfaces::action::Cmd;
using GoalHandleCmd = rclcpp_action::ClientGoalHandle<Cmd>;

using FollowPath = nav2_msgs::action::FollowPath;
using P2P = nav2_msgs::action::NavigateToPose;
using GoalHandleFollow = rclcpp_action::ServerGoalHandle<FollowPath>;
using GoalHandleP2P = rclcpp_action::ServerGoalHandle<P2P>;
using AE = amr_interfaces::action::AE;
using GoalHandleAE = rclcpp_action::ServerGoalHandle<AE>;

using namespace std::chrono_literals;
class Test : public rclcpp::Node
{
public:
explicit Test(const rclcpp::NodeOptions & options)
  : Node("amr_controller_test", options)
{
  using namespace std::placeholders;

  subcmd_client_ = this->create_client<amr_interfaces::srv::SubCmd>("sub_cmd");

  api_client_ = this->create_client<amr_interfaces::srv::API>("api");

  this->cmd_client_ = rclcpp_action::create_client<Cmd>(
      this->get_node_base_interface(),
      this->get_node_graph_interface(),
      this->get_node_logging_interface(),
      this->get_node_waitables_interface(),
      "cmd");

  exception_pub_ = this->create_publisher<amr_interfaces::msg::Exception>("exception", 10);

  battery_status_pub_ =
      this->create_publisher<amr_interfaces::msg::BatteryInfo>("battery_status", 10);

  amr_status_sub_ = this->create_subscription<amr_interfaces::msg::AMRStatus>(
      "amr_status", 10, std::bind(&Test::amr_status_callback, this, _1));

  this->ae_server_ptr_ = rclcpp_action::create_server<AE>(
      this->get_node_base_interface(),
      this->get_node_clock_interface(),
      this->get_node_logging_interface(),
      this->get_node_waitables_interface(),
      "ae",
      std::bind(&Test::handle_ae_goal, this, _1, _2),
      std::bind(&Test::handle_ae_cancel, this, _1),
      std::bind(&Test::handle_ae_accepted, this, _1));

  this->p2p_server_ptr_ = rclcpp_action::create_server<P2P>(
      this->get_node_base_interface(),
      this->get_node_clock_interface(),
      this->get_node_logging_interface(),
      this->get_node_waitables_interface(),
      "p2p",
      std::bind(&Test::handle_p2p_goal, this, _1, _2),
      std::bind(&Test::handle_p2p_cancel, this, _1),
      std::bind(&Test::handle_p2p_accepted, this, _1));

  this->follow_server_ptr_ = rclcpp_action::create_server<FollowPath>(
      this->get_node_base_interface(),
      this->get_node_clock_interface(),
      this->get_node_logging_interface(),
      this->get_node_waitables_interface(),
      "followpath",
      std::bind(&Test::handle_follow_goal, this, _1, _2),
      std::bind(&Test::handle_follow_cancel, this, _1),
      std::bind(&Test::handle_follow_accepted, this, _1));

  test_sub_ = this->create_subscription<std_msgs::msg::Int16>(
      "amr_test", 10, std::bind(&Test::test_callback, this, _1));

  map_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>("map", 10);
}

private:
  rclcpp_action::Client<Cmd>::SharedPtr cmd_client_;
  rclcpp::Client<amr_interfaces::srv::API>::SharedPtr api_client_;
  rclcpp::Client<amr_interfaces::srv::SubCmd>::SharedPtr subcmd_client_;
  rclcpp::Publisher<amr_interfaces::msg::Exception>::SharedPtr exception_pub_;
  rclcpp::Publisher<amr_interfaces::msg::BatteryInfo>::SharedPtr battery_status_pub_;
  rclcpp::Subscription<amr_interfaces::msg::AMRStatus>::SharedPtr amr_status_sub_;
  rclcpp::Subscription<std_msgs::msg::Int16>::SharedPtr test_sub_;
  rclcpp_action::Server<AE>::SharedPtr ae_server_ptr_;
  rclcpp_action::Server<P2P>::SharedPtr p2p_server_ptr_;
  rclcpp_action::Server<FollowPath>::SharedPtr follow_server_ptr_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;


void test_callback(const std_msgs::msg::Int16::SharedPtr msg)
{
  switch (msg->data) {
    case 0://init amr
      send_api_test(1);
      break;
    case 1://release amr
      send_api_test(2);
      break;
    case 2://get map
      send_api_test(3);
      break;
    case 11:
      send_cmd_test(1);//AE
      break;
    case 12:
      send_cmd_test(2);//P2P
      break;
    case 13:
      send_cmd_test(3);//Follow Path
      break;
    case 21:
      send_sub_cmd_test(1);//cancel
      break;
    case 22:
      send_sub_cmd_test(2);//pause
      break;
    case 23:
      send_sub_cmd_test(3);//resume
      break;
    case 31:
      send_exception(true);//exception
      break;
    case 32:
      send_exception(false);//normal
      break;
    case 41:
      send_battery_status(10);//low_power
      break;
    case 42:
      send_battery_status(90);//charging finish
      break;
    case 43:
      send_infrared_signal();//return charging finish
      break;
    case 5:
      send_map();//send map
      break;
    case 6:
      send_api_test(0);//get state machine statues
      break;
    default:
      break;
  }
}

void send_map()
{
  auto msg = std::make_unique<nav_msgs::msg::OccupancyGrid>();
  msg->header.stamp = get_clock()->now();
  msg->info.width = 1080;
  msg->info.height = 1980;
  msg->info.resolution = 5;
  msg->data.push_back(0);
  msg->data.push_back(1);
  msg->data.push_back(2);
  msg->data.push_back(3);
  msg->data.push_back(4);

  map_pub_->publish(std::move(msg));
}

void send_infrared_signal()
{
  auto msg = std::make_unique<amr_interfaces::msg::BatteryInfo>();
  msg->receive_infrared_signal = true;
  msg->header.stamp = get_clock()->now();
  battery_status_pub_->publish(std::move(msg));
}

void send_api_test(int case_)// init_amr:1, release_amr:2, get_map:3
{
  using namespace std::placeholders;
  auto request = std::make_shared<amr_interfaces::srv::API::Request>();
  request->api_id = case_;
  while (!api_client_->wait_for_service(1s)) {
    if (!rclcpp::ok()) {
      RCLCPP_ERROR(this->get_logger(), "Interrupted while waiting for the service. Exiting.");
      return;
    }
    RCLCPP_INFO(this->get_logger(), "service not available, waiting again...");
  }
  auto response_received_callback =
      [this](rclcpp::Client<amr_interfaces::srv::API>::SharedFuture future) {
    auto result = future.get();
    RCLCPP_INFO(this->get_logger(), "[API] execute success");
  };
  auto result = api_client_->async_send_request(request, response_received_callback);
}

void send_sub_cmd_test(int case_)// cancel:1, pasue:2, resume:3
{
  auto request = std::make_shared<amr_interfaces::srv::SubCmd::Request>();
  request->subcommand = case_;
  while (!subcmd_client_->wait_for_service(1s)) {
    if (!rclcpp::ok()) {
      RCLCPP_ERROR(this->get_logger(), "Interrupted while waiting for the service. Exiting.");
      return;
    }
    RCLCPP_INFO(this->get_logger(), "service not available, waiting again...");
  }
  auto response_received_callback =
      [this](rclcpp::Client<amr_interfaces::srv::SubCmd>::SharedFuture future) {
      RCLCPP_INFO(this->get_logger(), "[SubCmd] execute success");
  };
  auto result = subcmd_client_->async_send_request(request, response_received_callback);
}

void send_cmd_test(int case_)//AE:1, P2P:2, FOLLOWPATH:3
{
  using namespace std::placeholders;
  auto goal_msg = Cmd::Goal();
  goal_msg.command = case_;

  if (case_ == 3) {
    geometry_msgs::msg::PoseStamped pose1;
    pose1.pose.position.x = 1;
    pose1.pose.position.y = 1;
    pose1.pose.position.z = 1;
    geometry_msgs::msg::PoseStamped pose2;
    pose2.pose.position.x = 2;
    pose2.pose.position.y = 2;
    pose2.pose.position.z = 2;
    (goal_msg.path.poses).push_back(pose1);
    (goal_msg.path.poses).push_back(pose2);
  } else if (case_ == 2) {
    auto & pose1 = goal_msg.goal;
    pose1.pose.position.x = 3;
    pose1.pose.position.y = 3;
    pose1.pose.position.z = 3;
  }
  RCLCPP_INFO(this->get_logger(),"[Cmd] Sending goal");

  auto send_goal_options = rclcpp_action::Client<Cmd>::SendGoalOptions();
  send_goal_options.goal_response_callback =
      std::bind(&Test::goal_response_callback, this, _1);
  send_goal_options.feedback_callback =
      std::bind(&Test::feedback_callback, this, _1, _2);
  send_goal_options.result_callback =
      std::bind(&Test::result_callback, this, _1);
  this->cmd_client_->async_send_goal(goal_msg, send_goal_options);
}

void goal_response_callback(std::shared_future<GoalHandleCmd::SharedPtr> future)
{
  auto goal_handle = future.get();
  if (!goal_handle) {
    RCLCPP_INFO(this->get_logger(),"[Cmd] Goal was rejected by server");
  } else {
    RCLCPP_INFO(this->get_logger(),"[Cmd] Goal accepted by server, waiting for result");
  }
}

void feedback_callback(
    GoalHandleCmd::SharedPtr,
    const std::shared_ptr<const Cmd::Feedback> feedback)
{
  RCLCPP_INFO(this->get_logger(),"[Cmd] feedback callback x: %f, y: %f, z: %f",
      feedback->current_pose.pose.position.x,
      feedback->current_pose.pose.position.y,
      feedback->current_pose.pose.position.z);
}

void result_callback(const GoalHandleCmd::WrappedResult & result)
{
  switch (result.code) {
    case rclcpp_action::ResultCode::SUCCEEDED:
        break;
    case rclcpp_action::ResultCode::ABORTED:
        RCLCPP_ERROR(this->get_logger(), "Goal was aborted");
        return;
    case rclcpp_action::ResultCode::CANCELED:
        RCLCPP_ERROR(this->get_logger(), "Goal was canceled");
        return;
    default:
        RCLCPP_ERROR(this->get_logger(), "Unknown result code");
        return;
  }
  if (result.result->result) {
    RCLCPP_INFO(this->get_logger(),"[Cmd] result callback: success");
  } else {
    RCLCPP_INFO(this->get_logger(),"[Cmd] result callback: failed");
  }
}

void send_exception(bool exception)
{
  auto msg = std::make_unique<amr_interfaces::msg::Exception>();
  msg->header.stamp = get_clock()->now();
  msg->amr_exception = exception;
  exception_pub_->publish(std::move(msg));
}

void send_battery_status(int power_level)
{
  auto msg = std::make_unique<amr_interfaces::msg::BatteryInfo>();
  msg->battery_level = power_level;
  msg->header.stamp = get_clock()->now();
  battery_status_pub_->publish(std::move(msg));
}

void amr_status_callback(const amr_interfaces::msg::AMRStatus::SharedPtr msg)
{
  RCLCPP_INFO(this->get_logger(), "[AMRStatus] status_change_id: %d", msg->status_change_id);
  RCLCPP_INFO(this->get_logger(),
      "[AMRStatus] amr_exception: %d, error_code: %d", msg->amr_exception, msg->error_code);
  RCLCPP_INFO(this->get_logger(), "[AMRStatus] current_state: %d", msg->current_state);
  RCLCPP_INFO(this->get_logger(), "[AMRStatus] battery_level: %d", msg->battery_level);
  RCLCPP_INFO(this->get_logger(), "[AMRStatus] mileage: %d", msg->mileage);
  RCLCPP_INFO(this->get_logger(), "[AMRStatus] current point x: %f, y: %f, z: %f",
      msg->current_pose.pose.position.x,
      msg->current_pose.pose.position.y,
      msg->current_pose.pose.position.z);
}

rclcpp_action::GoalResponse handle_ae_goal(
    const rclcpp_action::GoalUUID & uuid,
    std::shared_ptr<const AE::Goal> goal)
{
  (void) uuid;
  RCLCPP_INFO(this->get_logger(), "Received request to handle AE goal");
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse handle_ae_cancel(
    const std::shared_ptr<GoalHandleAE> goal_handle)
{
  RCLCPP_INFO(this->get_logger(), "Received request to cancel AE goal");
  return rclcpp_action::CancelResponse::ACCEPT;
}

void handle_ae_accepted(const std::shared_ptr<GoalHandleAE> goal_handle)
{
  using namespace std::placeholders;
  std::thread{std::bind(&Test::execute_ae, this, _1), goal_handle}.detach();
}

void execute_ae(const std::shared_ptr<GoalHandleAE> goal_handle)
{
  rclcpp::Rate loop_rate(1);
  auto feedback = std::make_shared<AE::Feedback>();
  auto & pose1 = feedback->current_pose;
  auto result = std::make_shared<AE::Result>();
  for (int i=0; i<20; i++) {
    if (goal_handle->is_canceling()) {
      goal_handle->canceled(result);
      RCLCPP_INFO(this->get_logger(), "AE Goal canceled");
      return;
    }
    pose1.pose.position.x = i;
    pose1.pose.position.y = i;
    pose1.pose.position.z = i;
    goal_handle->publish_feedback(feedback);
    RCLCPP_INFO(this->get_logger(), "AE Publish feedback");
    std::this_thread::sleep_for(std::chrono::seconds(1));
  }
  if (rclcpp::ok()) {
    goal_handle->succeed(result);
    RCLCPP_INFO(this->get_logger(), "AE Goal succeeded");
  }
}

rclcpp_action::GoalResponse handle_p2p_goal(
    const rclcpp_action::GoalUUID & uuid,
    std::shared_ptr<const P2P::Goal> goal)
{
  (void) uuid;
  RCLCPP_INFO(this->get_logger(), "[Follow Path Goal] goal x: %f, y: %f, z: %f",
      goal->pose.pose.position.x,
      goal->pose.pose.position.x,
      goal->pose.pose.position.z);
  RCLCPP_INFO(this->get_logger(), "Received request to handle P2P goal");
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse handle_p2p_cancel(
    const std::shared_ptr<GoalHandleP2P> goal_handle)
{
  RCLCPP_INFO(this->get_logger(), "Received request to cancel P2P goal");
  return rclcpp_action::CancelResponse::ACCEPT;
}

void handle_p2p_accepted(const std::shared_ptr<GoalHandleP2P> goal_handle)
{
  using namespace std::placeholders;
  std::thread{std::bind(&Test::execute_p2p, this, _1), goal_handle}.detach();
}

void execute_p2p(const std::shared_ptr<GoalHandleP2P> goal_handle)
{
  rclcpp::Rate loop_rate(1);
  auto feedback = std::make_shared<P2P::Feedback>();
  auto & pose1 = feedback->current_pose;
  auto result = std::make_shared<P2P::Result>();
  for (int i=0; i<20; i++) {
    if (goal_handle->is_canceling()) {
      goal_handle->canceled(result);
      RCLCPP_INFO(this->get_logger(), "P2P Goal canceled");
      return;
    }
    pose1.pose.position.x = i;
    pose1.pose.position.y = i;
    pose1.pose.position.z = i;
    goal_handle->publish_feedback(feedback);
    RCLCPP_INFO(this->get_logger(), "P2P Publish feedback");
    loop_rate.sleep();
  }
  if (rclcpp::ok()) {
    goal_handle->succeed(result);
    RCLCPP_INFO(this->get_logger(), "P2P Goal succeeded");
  }
}

rclcpp_action::GoalResponse handle_follow_goal(
    const rclcpp_action::GoalUUID & uuid,
    std::shared_ptr<const FollowPath::Goal> goal)
{
  (void) uuid;
  std::vector<geometry_msgs::msg::PoseStamped> vec = goal->path.poses;
  std::vector <geometry_msgs::msg::PoseStamped>::iterator iter = vec.begin();
  int num = 0;
  while (iter != vec.end()){
    RCLCPP_INFO(this->get_logger(), "[Follow Path Goal] path point%d x: %f, y: %f, z: %f",
        num++,
        (*iter).pose.position.x,
        (*iter).pose.position.y,
        (*iter).pose.position.z);
	    iter++;
  }
  RCLCPP_INFO(this->get_logger(), "Received request to handle FollowPath goal");
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse handle_follow_cancel(
    const std::shared_ptr<GoalHandleFollow> goal_handle)
{
  RCLCPP_INFO(this->get_logger(), "Received request to cancel FollowPath goal");
  return rclcpp_action::CancelResponse::ACCEPT;
}

void handle_follow_accepted(const std::shared_ptr<GoalHandleFollow> goal_handle)
{
  using namespace std::placeholders;
  std::thread{std::bind(&Test::execute_follow, this, _1), goal_handle}.detach();
}

void execute_follow(const std::shared_ptr<GoalHandleFollow> goal_handle)
{
  rclcpp::Rate loop_rate(1);
  auto feedback = std::make_shared<FollowPath::Feedback>();
  auto & distance = feedback->distance_to_goal;
  auto result = std::make_shared<FollowPath::Result>();
  for (int i=0; i<20; i++) {
    if (goal_handle->is_canceling()) {
      goal_handle->canceled(result);
      RCLCPP_INFO(this->get_logger(), "FollowPath Goal canceled");
      return;
    }
    distance = 20 - i;
    goal_handle->publish_feedback(feedback);
    RCLCPP_INFO(this->get_logger(), "FollowPath Publish feedback");
    loop_rate.sleep();
  }
  if (rclcpp::ok()) {
    goal_handle->succeed(result);
    RCLCPP_INFO(this->get_logger(), "FollowPath Goal succeeded");
  }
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
