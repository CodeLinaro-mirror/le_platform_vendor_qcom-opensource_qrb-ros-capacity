<<<<<<< PATCH SET (a6f112 robotic-service: Fix moveit version problem for object manip)
<<<<<<< HEAD   (2c42ff Merge 7d9cf0c17ff898e9a95366b7162d1070bfea1a1a on remote bra)
=======
// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "object_manipulation_service/robot_algorithms.hpp"
#include <iostream>
#include <ament_index_cpp/get_package_share_directory.hpp>
// using RvAction = manipulator_interfaces::action::Manipulator;
// using GoalHandleAction = rclcpp_action::ServerGoalHandle<RvAction>;
using namespace rm;
namespace enc = sensor_msgs::image_encodings;
RetailManipulator::RetailManipulator(const std::shared_ptr<rclcpp::Node>& node) : node_(node), traj_flag_(false), detailed_info(detailInfo::INITIAL), object_floor(floor::INVALID_FLOOR),
    mission_state(missionState::NO_MISSION), object_state(seen::NOT_SEEN), holding_(false), grasp_num_(-1), grasped_num_(0), obstacle_avoidance_(false), tf_buffer_(node_->get_clock())
{
    std::string package_share_directory = ament_index_cpp::get_package_share_directory("object_manipulation_service");
    std::string joints_file_path = package_share_directory + "/config/joints.yaml";
    std::string params_file_path = package_share_directory + "/config/params.yaml";
    std::cout << joints_file_path << std::endl;
    pose_estimator_ = std::make_shared<PoseEstimator>(node_);
    readParamFromYaml(params_file_path);
    readJointsFromYaml(joints_file_path);
   
    // std::cout << x2_ << std::endl;
    // point_cloud_processing = rv_pcp::CreatePointCloudProcessing();
    traj_result_sub_ = node_->create_subscription<moveit_msgs::action::ExecuteTrajectory_Result>(
            "/execute_trajectory/result", 10, std::bind(&RetailManipulator::trajResultCallback, this, std::placeholders::_1));
    camera_info_sub_ = node_->create_subscription<sensor_msgs::msg::CameraInfo>(
        "/arm_camera/color/camera_info", 10, std::bind(&RetailManipulator::cameraInfoCallback, this, std::placeholders::_1));
    // depth_sub_ = node_->create_subscription<sensor_msgs::msg::Image>(
    //     "/arm_camera/depth/image_raw", 10, std::bind(&RetailManipulator::pointCloudFilter, this, std::placeholders::_1));
    // if(enable_transform_)
    // {
        // Create publisher for point cloud
    pointcloud_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>(transform_topic_name_, 10);
    pointcloud_sub_ = node_->create_subscription<sensor_msgs::msg::PointCloud2>(
        "/arm_camera/depth/points", 10, std::bind(&RetailManipulator::pointCloudTransfer, this, std::placeholders::_1));
    // }

    set_pub_ = node_->create_publisher<rm_ros_interfaces::msg::Gripperset>("rm_driver/set_gripper_position_cmd", 10);
    pick_pub_ = node_->create_publisher<rm_ros_interfaces::msg::Gripperpick>("rm_driver/set_gripper_pick_cmd", 10);
    movel_pub_ = node_->create_publisher<rm_ros_interfaces::msg::Movel>("rm_driver/movel_cmd", 10);
    yolo_wake_pub_ = node_->create_publisher<std_msgs::msg::Bool>("/yolo/wake_flag", rclcpp::QoS(rclcpp::QoSInitialization::from_rmw(wake_qos), wake_qos));
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(tf_buffer_);
    
    octomap_client_ = node_->create_client<std_srvs::srv::Empty>("/clear_octomap");
    
    static const std::string PLANNING_GROUP = "arm";
    move_group_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(node_, PLANNING_GROUP);
    move_group_->allowReplanning(true);
    robot_model_loader_ = std::make_shared<robot_model_loader::RobotModelLoader>(node_, "robot_description");
    kinematic_model_ = robot_model_loader_->getModel();
    kinematic_state_ = std::make_shared<moveit::core::RobotState>(kinematic_model_);
    kinematic_state_->setToDefaultValues();
    std::string end_effector_link = move_group_->getEndEffectorLink();
    RCLCPP_INFO(node_->get_logger(), "end_effector_link is %s", end_effector_link.c_str());
    // wait for move group to init
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    auto request = std::make_shared<std_srvs::srv::Empty::Request>();
    octomap_client_->async_send_request(request);
    RCLCPP_INFO(node_->get_logger(), "Clear Octomap!");
    if(gripper_type == gripperType::SOFTGRIPPER)
    {
        connect_gripper();
    }
    else if(gripper_type == gripperType::HARDGRIPPER)
    {
        if(obstacle_avoidance_)
        {
            attach_extension_to_gripper();
        }
    }
    bool result = false;
    while(!result)
    {
        result = add_robotBase_as_collision();
    }
    result = false;
    while(!result)
    {
        result = add_releasebox_as_collision();
    }
    result = false;
    while(!result)
    {
        result = add_groud_as_collision();
    }
    // add_robotBase_as_collision();
    // add_releasebox_as_collision();
    // add_cable_as_collision();
    // add_groud_as_collision();
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    standby();
    gripper_open();
    RCLCPP_INFO(node_->get_logger(), "RetailManipulator inited");
}

RetailManipulator::~RetailManipulator()
{
    if(gripper_type == gripperType::SOFTGRIPPER)
    {
        disconnect_gripper();
    }
    else if(gripper_type == gripperType::HARDGRIPPER)
    {
        remove_attached_object(left_gripper_extension);
        remove_attached_object(right_gripper_extension);
    }
    standby();
    // update_thread kill
}

void RetailManipulator::cameraInfoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr msg) 
{
    rvCameraIntrinsic depthIntrinsic;
    depthIntrinsic.principalPoint[0] = msg->k[2];
    depthIntrinsic.principalPoint[1] = msg->k[5];
    depthIntrinsic.focalLength[0] = msg->k[0];
    depthIntrinsic.focalLength[1] = msg->k[4];
    // point_cloud_processing->setIntrinsic(&depthIntrinsic);
    RCLCPP_INFO(node_->get_logger(), "px is %f, py is %f, cx is %f, cy is %f", depthIntrinsic.principalPoint[0], depthIntrinsic.principalPoint[1], depthIntrinsic.focalLength[0], depthIntrinsic.focalLength[1]);
    RCLCPP_INFO(node_->get_logger(), "Depth Intrinsic settled");
    camera_info_received_ = true;
    camera_info_sub_.reset();
}

void RetailManipulator::state_machine_scan_once()
{
    RCLCPP_INFO(node_->get_logger(), "state_machine started, version: scan once");
    mission_state = missionState::PROCESSING;
    detailed_info = detailInfo::IN_STATE_MACHINE;
    int count = 0;
    auto wake_msg = std::make_shared<std_msgs::msg::Bool>();
    while(mission_state != missionState::SUCCESS)
    {
        RCLCPP_INFO(node_->get_logger(), "current need to grasp %d objects", grasp_num_);
        RCLCPP_INFO(node_->get_logger(), "current goal objects size is %d", goal_objects_.size());
        RCLCPP_INFO(node_->get_logger(), "current mission_state is %s", missionStateEnumToString(mission_state).c_str());
        if(count >= 3)
        {
            mission_state = missionState::FAIL;
            detailed_info = detailInfo::SCAN_NOT_SEEN;
            wake_msg->data = false;
            yolo_wake_pub_->publish(*wake_msg);
            RCLCPP_INFO(node_->get_logger(), "publish to let yolo sleep!");
            pose_estimator_->endPoseEstimation();
            update_stop();
            robot_state = STANDBY;
            // break;
        }
        if(grasp_num_ == 0)
        {
            mission_state = missionState::SUCCESS;
            detailed_info = detailInfo::MISSION_SUCCESS;
            robot_state = STANDBY;
            // break;
        }
        if(goal_objects_.size() == 0 && grasp_num_ > 0)
        {
            mission_state = missionState::FAIL;
            robot_state = STANDBY;
            // break;
        }
        auto wake_msg = std::make_shared<std_msgs::msg::Bool>();
        switch (robot_state)
        {
            case SCAN:
                scan(count);
                count++;
                if(object_state == seen::NOT_SEEN)
                {
                    robot_state = SCAN;
                }
                else
                {
                    robot_state = GRASP;
                    grasp_num_ = grasp_count(goal_objects_.size());
                }
                wake_msg->data = false;
                yolo_wake_pub_->publish(*wake_msg);
                RCLCPP_INFO(node_->get_logger(), "publish to let yolo sleep!");
                pose_estimator_->endPoseEstimation();
                update_stop();
                break;
            case GRASP:
                grasp();
                break;
            case RELEASE:
                release();
                break;
            case STANDBY:
                standby();
                break;
            case GRASP_FAIL:
                // foced_go_back();
                if(holding_)
                {
                    robot_state = RELEASE;
                }
                else
                {
                    goal_objects_.erase(goal_objects_.begin());
                    if (goal_objects_.empty()) 
                    {
                        robot_state = STANDBY;
                    }
                    else
                    {
                        robot_state = GRASP;
                    }
                }
                break;
            case RELEASE_FAIL:
                if(holding_)
                {
                    robot_state = RELEASE;
                }
                else
                {
                    robot_state = STANDBY;
                }
                break;
            default:
                mission_state == missionState::FAIL;
                object_state = seen::NOT_SEEN;
                break;
        }
        if(mission_state == missionState::FAIL)
        {
            robot_state = STANDBY;
            break;
        }
    }
    if(mission_state == missionState::SUCCESS)
    {
        standby();
        goal_objects_.clear();
    }
    grasp_num_ = -1;
}

void RetailManipulator::state_machine_scan_multi()
{
    RCLCPP_INFO(node_->get_logger(), "state_machine started, version: scan multiple times");
    mission_state = missionState::PROCESSING;
    detailed_info = detailInfo::IN_STATE_MACHINE;
    int count = 0;
    int failed_times = 0;
    int release_fail_count = 0;
    auto wake_msg = std::make_shared<std_msgs::msg::Bool>();
    while(mission_state != missionState::SUCCESS)
    {
        // RCLCPP_INFO(node_->get_logger(), "current need to grasp %d objects", grasp_num_);
        RCLCPP_INFO(node_->get_logger(), "current goal objects size is %d", goal_objects_.size());
        RCLCPP_INFO(node_->get_logger(), "current mission_state is %s", missionStateEnumToString(mission_state).c_str());
        if(count >= 3)
        {
            mission_state = missionState::FAIL;
            detailed_info = detailInfo::SCAN_NOT_SEEN;
            wake_msg->data = false;
            yolo_wake_pub_->publish(*wake_msg);
            RCLCPP_INFO(node_->get_logger(), "publish to let yolo sleep!");
            pose_estimator_->endPoseEstimation();
            update_stop();
            robot_state = STANDBY;
            // break;
        }
        if(grasp_num_ == 0)
        {
            mission_state = missionState::SUCCESS;
            detailed_info = detailInfo::MISSION_SUCCESS;
            robot_state = STANDBY;
            // break;
        }
        if(goal_objects_.size() == 0 && grasp_num_ > 0 && count == 2 || goal_objects_.size() == 0 && grasp_num_ > 0 && failed_times == 2)
        {
            mission_state = missionState::FAIL;
            robot_state = STANDBY;
            // break;
        }
        if(enable_escape_)
        {
            if(release_fail_count >= max_release_times_)
            {
                get_rid_of_obstacle(release_fail_count);
            }
        }
        auto request = std::make_shared<std_srvs::srv::Empty::Request>();
        auto wake_msg = std::make_shared<std_msgs::msg::Bool>();
        switch (robot_state)
        {
            case SCAN:
                // auto request = std::make_shared<std_srvs::srv::Empty::Request>();
                octomap_client_->async_send_request(request);
                RCLCPP_INFO(node_->get_logger(), "Clear Octomap!");
                if(!goal_objects_.empty())
                    goal_objects_.clear();
                if(!pose_estimator_->bottles.empty())
                    pose_estimator_->bottles.clear();
                scan(count);
                count++;
                if(object_state == seen::NOT_SEEN)
                {
                    robot_state = SCAN;
                }
                else
                {
                    robot_state = GRASP;
                    grasp_num_ = grasp_count(goal_objects_.size());
                    RCLCPP_INFO(node_->get_logger(), "current need to grasp %d objects", grasp_num_);
                    count = 0;
                    object_state = seen::NOT_SEEN;
                }
                wake_msg->data = false;
                yolo_wake_pub_->publish(*wake_msg);
                RCLCPP_INFO(node_->get_logger(), "publish to let yolo sleep!");
                pose_estimator_->endPoseEstimation();
                update_stop();
                break;
            case GRASP:
                grasp();
                break;
            case RELEASE:
                release(release_fail_count);
                break;
            case STANDBY:
                standby();
                break;
            case GRASP_FAIL:
                RCLCPP_INFO(node_->get_logger(), "!!!!! GRASP FAIL !!!!!");
                if(holding_)
                {
                    robot_state = RELEASE;
                }
                else
                {
                    goal_objects_.erase(goal_objects_.begin());
                    if (goal_objects_.empty()) 
                    {
                        robot_state = STANDBY;
                        failed_times++;
                    }
                    else
                    {
                        robot_state = GRASP;
                    }
                }
                break;
            case RELEASE_FAIL:
                if(holding_)
                {
                    release_fail_count++;
                    robot_state = RELEASE;
                }
                else
                {
                    release_fail_count++;
                    robot_state = STANDBY;
                }
                break;
            default:
                mission_state == missionState::FAIL;
                object_state = seen::NOT_SEEN;
                break;
        }
        if(mission_state == missionState::FAIL)
        {
            robot_state = STANDBY;
            break;
        }
    }
    if(mission_state == missionState::SUCCESS)
    {
        standby();
        goal_objects_.clear();
    }
    grasp_num_ = -1;
}

void RetailManipulator::action_execute(const std::shared_ptr<GoalHandleAction> goal_handle)
{
    auto request = std::make_shared<std_srvs::srv::Empty::Request>();
    octomap_client_->async_send_request(request);
    RCLCPP_INFO(node_->get_logger(), "Clear Octomap!");
    RCLCPP_INFO(node_->get_logger(), "Executing goal");
    const auto goal = goal_handle->get_goal();
    auto result = std::make_shared<RvAction::Result>();
    object_type_ = goal->obj_type;
    RCLCPP_INFO(node_->get_logger(), "obj_type is %s", object_type_.c_str());
    obj_num_ = goal->obj_num;
    object_pose_in_map_ = goal->pose;
    RCLCPP_INFO(node_->get_logger(), "object_pose_in_map_ transform in map x is %f", object_pose_in_map_.position.x);
    RCLCPP_INFO(node_->get_logger(), "object_pose_in_map_ transform in map y is %f", object_pose_in_map_.position.y);
    RCLCPP_INFO(node_->get_logger(), "object_pose_in_map_ transform in map z is %f", object_pose_in_map_.position.z);
    RCLCPP_INFO(node_->get_logger(), "object_pose_in_map_ orientation in map x is %f", object_pose_in_map_.orientation.x);
    RCLCPP_INFO(node_->get_logger(), "object_pose_in_map_ orientation in map y is %f", object_pose_in_map_.orientation.y);
    RCLCPP_INFO(node_->get_logger(), "object_pose_in_map_ orientation in map z is %f", object_pose_in_map_.orientation.z);
    RCLCPP_INFO(node_->get_logger(), "object_pose_in_map_ orientation in map w is %f", object_pose_in_map_.orientation.w);
    robot_state = state::SCAN;
    convertObjectPose(object_pose_in_map_);
    set_object_floor(object_pose_in_map_);
    setArmTransformStamped();
    transformTowardsGoods(object_pose_);
    std::cout << object_floor << std::endl;
    gripper_open();
    if(scan_times == "once")
    {
        state_machine_scan_once();
    }
    else if(scan_times == "multi")
    {
        state_machine_scan_multi();
    }
    pose_estimator_->clearBottles();
    if(mission_state == missionState::SUCCESS)
    {
      result->mission_result = "SUCCESS";
      result->success_num = grasped_num_;
      result->detail = detailInfoEnumToString(detailed_info) + detail;
      goal_handle->succeed(result);
      RCLCPP_INFO(node_->get_logger(), "Goal succeeded");
    }
    else if(mission_state == missionState::FAIL)
    {
      result->mission_result = "FAIL";
      result->success_num = grasped_num_;
      result->detail = detailInfoEnumToString(detailed_info) + detail;
      goal_handle->abort(result);
      RCLCPP_INFO(node_->get_logger(), "Goal failed");
    }
    grasped_num_ = 0;
}

int RetailManipulator::grasp_count(int current_seen_num)
{
    int result;
    if(current_seen_num >= obj_num_)
    {
        result = obj_num_;
    }
    else
    {
        result = current_seen_num;
        detail = " Currently through detection, robot arm only see " + std::to_string(current_seen_num) + " " + object_type_;
    }
    RCLCPP_INFO(node_->get_logger(), "current grasp num is %d", result);
    return result;
}

void RetailManipulator::set_object_floor(geometry_msgs::msg::Pose map_pose)
{
    double first_height = first_floor_bottom_height_ + 0.325;
    double second_height = second_floor_bottom_height_ + 0.325;
    double third_height = third_floor_bottom_height_ + 0.325;
    if(map_pose.position.z >= first_height && map_pose.position.z < second_height)
    {
        object_floor = floor::FIRST_FLOOR;
    }
    else if (map_pose.position.z >= second_height && map_pose.position.z < third_height)
    {
        object_floor = floor::SECOND_FLOOR;
    }
}

void RetailManipulator::getObjectFloor(GoalObject& obj)
{
    // geometry_msgs::msg::Pose obj_map_pose;
    // tf2::doTransform(obj.GoalPos, obj_map_pose, armTransformStamped);
    // RCLCPP_WARN(node_->get_logger(), "current obj in map: x %f  y %f  z %f", obj_map_pose.position.x, obj_map_pose.position.y, obj_map_pose.position.z);
    if(obj.GoalPos.position.z >= first_floor_bottom_height_ && obj.GoalPos.position.z < first_floor_bottom_height_+0.2)
        obj.floor_ = floor::FIRST_FLOOR;
    else if (obj.GoalPos.position.z >= second_floor_bottom_height_ && obj.GoalPos.position.z < second_floor_bottom_height_+0.2)
        obj.floor_ = floor::SECOND_FLOOR;
    else if (obj.GoalPos.position.z >= third_floor_bottom_height_)
        obj.floor_ = floor::THIRD_FLOOR;
    else
    {
        obj.floor_ = floor::INVALID_FLOOR;
        RCLCPP_WARN(node_->get_logger(), "current obj in arm_base_link: x %f  y %f  z %f,  floor is INVALID!", obj.GoalPos.position.x, obj.GoalPos.position.y, obj.GoalPos.position.z);
    }
}

geometry_msgs::msg::Pose RetailManipulator::calnewpose_xyz(geometry_msgs::msg::Pose goal, double x, double y, double z)
{
    geometry_msgs::msg::Pose result;
    tf2::Transform delta_pose;
    delta_pose.setOrigin(tf2::Vector3(x, y, z));
    delta_pose.setRotation(tf2::Quaternion(0, 0, 0, 1));

    tf2::Transform target_pose;
    target_pose.setOrigin(tf2::Vector3(goal.position.x, goal.position.y, goal.position.z));
    target_pose.setRotation(tf2::Quaternion(goal.orientation.x, goal.orientation.y, goal.orientation.z, goal.orientation.w));

    tf2::Transform result_pose;
    result_pose = target_pose * delta_pose;

    result.position.x = result_pose.getOrigin().getX();
    result.position.y = result_pose.getOrigin().getY();
    result.position.z = result_pose.getOrigin().getZ();
    result.orientation.x = result_pose.getRotation().getX();
    result.orientation.y = result_pose.getRotation().getY();
    result.orientation.z = result_pose.getRotation().getZ();
    result.orientation.w = result_pose.getRotation().getW();

    return result;
}

geometry_msgs::msg::Pose RetailManipulator::transformToEndEffPose(geometry_msgs::msg::Pose & pose_link8)
{
    geometry_msgs::msg::Pose result;
    tf2::Transform link8to00_pose;
    link8to00_pose.setOrigin(tf2::Vector3(0.0, 0.0, 0.0));
    link8to00_pose.setRotation(tf2::Quaternion(0, -0.707108, 0, 0.707105));
    tf2::Transform origin_pose;
    origin_pose.setOrigin(tf2::Vector3(pose_link8.position.x, pose_link8.position.y, pose_link8.position.z));
    origin_pose.setRotation(tf2::Quaternion(pose_link8.orientation.x, pose_link8.orientation.y, pose_link8.orientation.z, pose_link8.orientation.w));
    tf2::Transform result_pose;
    result_pose = origin_pose * link8to00_pose;

    result.position.x = result_pose.getOrigin().getX();
    result.position.y = result_pose.getOrigin().getY();
    result.position.z = result_pose.getOrigin().getZ();
    result.orientation.x = result_pose.getRotation().getX();
    result.orientation.y = result_pose.getRotation().getY();
    result.orientation.z = result_pose.getRotation().getZ();
    result.orientation.w = result_pose.getRotation().getW();
    return result;
}

void RetailManipulator::waitForCompletionOrStop()
{
    std::unique_lock<std::mutex> lock(traj_mutex_);
    cv_.wait(lock, [this] { return traj_flag_ || cancel; });

    if (cancel)
    {
        move_group_->stop();
    }
    traj_flag_ = false; // 重置标志位

}

void RetailManipulator::trajResultCallback(const moveit_msgs::action::ExecuteTrajectory_Result::SharedPtr msg)
{
    RCLCPP_INFO(node_->get_logger(), "****************************current trajectory finish********************");
    std::lock_guard<std::mutex> lock(traj_mutex_);
    if (msg->error_code.val == moveit_msgs::msg::MoveItErrorCodes::SUCCESS)
    {
        traj_flag_ = true;
        cv_.notify_all();
        RCLCPP_INFO(node_->get_logger(), "MoveIt action succeeded!");
    }
    else
    {
        RCLCPP_WARN(node_->get_logger(), "MoveIt action failed with error code %d", msg->error_code.val);
    }
    // for (const auto &status : msg->status_list)
    // {
    //     if (status.status == action_msgs::msg::GoalStatus::STATUS_SUCCEEDED)
    //     {
    //         traj_flag_ = true;
    //         cv_.notify_all();
    //         break;
    //     }
    // }
}

bool RetailManipulator::successfully_execute(geometry_msgs::msg::Pose begin, geometry_msgs::msg::Pose end)
{
    bool flag = false;
    RCLCPP_INFO(node_->get_logger(), "begin transform in arm_base_link x is %f", begin.position.x);
    RCLCPP_INFO(node_->get_logger(), "begin transform y is %f", begin.position.y);
    RCLCPP_INFO(node_->get_logger(), "begin transform z is %f", begin.position.z);
    RCLCPP_INFO(node_->get_logger(), "end transform in arm_base_link x is %f", end.position.x);
    RCLCPP_INFO(node_->get_logger(), "end transform y is %f", end.position.y);
    RCLCPP_INFO(node_->get_logger(), "end transform z is %f", end.position.z);
    double moved_distance = std::sqrt(std::pow(begin.position.x - end.position.x, 2) + std::pow(begin.position.y - end.position.y, 2) + std::pow(begin.position.z - end.position.z, 2));
    RCLCPP_INFO(node_->get_logger(), "moved distance is %f", moved_distance);
    if(moved_distance >= 0.02)
    {
        flag = true;
    }
    else
    {
        RCLCPP_ERROR(node_->get_logger(), "Robot Arm didn't move!! Execute Fail!!");
    }
    return flag;
}

trajectory RetailManipulator::gotoDestinationAsyncMove(geometry_msgs::msg::Pose goal, std::string process)
{
    bool successfully_executed = false;
    trajectory result;
    int count = 0;
    while(result != trajectory::MOVE_SUCCESS && count < 2)
    {
        move_group_->setJointValueTarget(goal, "Link00");
        RCLCPP_INFO(node_->get_logger(), "%s goalPos transform in arm_base_link x is %f", process.c_str(), goal.position.x);
        RCLCPP_INFO(node_->get_logger(), "%s goalPos transform in arm_base_link y is %f", process.c_str(), goal.position.y);
        RCLCPP_INFO(node_->get_logger(), "%s goalPos transform in arm_base_link z is %f", process.c_str(), goal.position.z);
        RCLCPP_INFO(node_->get_logger(), "%s goalPos orientation in arm_base_link x is %f", process.c_str(), goal.orientation.x);
        RCLCPP_INFO(node_->get_logger(), "%s goalPos orientation in arm_base_link y is %f", process.c_str(), goal.orientation.y);
        RCLCPP_INFO(node_->get_logger(), "%s goalPos orientation in arm_base_link z is %f", process.c_str(), goal.orientation.z);
        RCLCPP_INFO(node_->get_logger(), "%s goalPos orientation in arm_base_link w is %f", process.c_str(), goal.orientation.w);
        // move_group_->asyncMove();
        auto before_execute = move_group_->getCurrentPose();
        auto res = move_group_->move();
        auto after_execute = move_group_->getCurrentPose();
        if(res == moveit::core::MoveItErrorCode::TIMED_OUT)
        {
            detailed_info = detailInfo::MOVEIT_TIMED_OUT;
            // do sth to try again, maybe change some angle
            result = trajectory::TIMED_OUT;
        }
        else if(res == moveit::core::MoveItErrorCode::SUCCESS)
        {
            if(successfully_execute(before_execute.pose, after_execute.pose))
            {
                result = trajectory::MOVE_SUCCESS;
            }
            else
            {
                result = trajectory::EXECUTE_FAIL;
            }
        }
        else
        {
            result = trajectory::EXECUTE_FAIL;
        }
        count++;
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    return result;
    // waitForCompletionOrStop();
}

trajectory RetailManipulator::gotoDestinationAsyncJointValueMove(std::vector<double> joints)
{
    bool successfully_executed = false;
    trajectory result;
    int count = 0;
    while(result != trajectory::MOVE_SUCCESS && count < 2)
    {
        move_group_->setJointValueTarget(joints);
        // move_group_->asyncMove();
        auto before_execute = move_group_->getCurrentPose();
        auto res = move_group_->move();
        auto after_execute = move_group_->getCurrentPose();
        if(res == moveit::core::MoveItErrorCode::TIMED_OUT)
        {
            detailed_info = detailInfo::MOVEIT_TIMED_OUT;
            // do sth to try again, maybe change some angle
            result = trajectory::TIMED_OUT;
        }
        else if(res == moveit::core::MoveItErrorCode::SUCCESS)
        {
            if(successfully_execute(before_execute.pose, after_execute.pose))
            {
                result = trajectory::MOVE_SUCCESS;
            }
            else
            {
                result = trajectory::EXECUTE_FAIL;
            }
        }
        else
        {
            result = trajectory::EXECUTE_FAIL;
        }
        count++;
    }
    return result;
    // waitForCompletionOrStop();
}

std::vector<geometry_msgs::msg::Pose> RetailManipulator::convertTrajectoryToPoses(const moveit_msgs::msg::RobotTrajectory& trajectory, const moveit::core::RobotStatePtr& kinematic_state, const std::string& end_effector_link) 
{
    std::vector<geometry_msgs::msg::Pose> poses;
    for (const auto& point : trajectory.joint_trajectory.points) {
        kinematic_state->setJointGroupPositions("arm", point.positions);
        const Eigen::Isometry3d& end_effector_state = kinematic_state->getGlobalLinkTransform(end_effector_link);
        geometry_msgs::msg::Pose pose = tf2::toMsg(end_effector_state);
        poses.push_back(pose);
        RCLCPP_INFO(node_->get_logger(), "convertTrajectoryToPose position x is %f, y is %f, z is %f", pose.position.x,
            pose.position.y, pose.position.z);
    }
    return poses;
}

bool RetailManipulator::arePosesCollinear(const std::vector<geometry_msgs::msg::Pose>& poses, float max_distance, double tolerance, int max_non_collinear_points) 
{
    if (poses.size() < 3) return true; // Less than 3 points are always collinear
    int length = poses.size();
    Eigen::Vector3d p0(poses[0].position.x, poses[0].position.y, poses[0].position.z);
    // Eigen::Vector3d p1(poses[1].position.x, poses[1].position.y, poses[1].position.z);
    Eigen::Vector3d pl(poses[length-1].position.x, poses[length-1].position.y, poses[length-1].position.z);
    Eigen::Vector3d direction = (pl - p0).normalized();

    int non_collinear_count = 0;

    for (size_t i = 2; i < length; ++i) {
        Eigen::Vector3d pi(poses[i].position.x, poses[i].position.y, poses[i].position.z);
        Eigen::Vector3d current_direction = (pi - p0).normalized();
        // if (!direction.isApprox(current_direction, tolerance)) 
        if (direction.dot(current_direction) < tolerance && euclideanDistancexyz(poses[0], poses[i]) > max_distance/2) 
        {
            RCLCPP_INFO(node_->get_logger(), "Dot result is %f", direction.dot(current_direction));
            non_collinear_count++;
            if (non_collinear_count > max_non_collinear_points) {
                return false;
            }
        }
    }
    return true;
}

bool RetailManipulator::arePosesCollinear(const std::vector<geometry_msgs::msg::Pose>& poses, float max_distance, float tolerance) 
{
    if (poses.size() < 3) return true; // Less than 3 points are always collinear
    float current_distance;
    for (size_t i = 0; i < poses.size(); i++)
    {
        if(i % 5 == 0)
        {
            current_distance = euclideanDistancexyz(poses[0], poses[i]);
            RCLCPP_INFO(node_->get_logger(), "current_pose position x is %f, y is %f, z is %f", poses[0].position.x,
                poses[0].position.y, poses[0].position.z);
            RCLCPP_INFO(node_->get_logger(), "traj_pose position x is %f, y is %f, z is %f", poses[i].position.x,
                poses[i].position.y, poses[i].position.z);
            if(current_distance > max_distance + tolerance)
            {
                RCLCPP_INFO(node_->get_logger(), "current_distance is %f, max_distance is %f, cannot grasp!", current_distance, max_distance);
                return false;
            }
        }
    }
    return true;
}

bool RetailManipulator::cartesianPathPlanRes(geometry_msgs::msg::Pose goal)
{
    tf2::Transform link00to8_pose;
    link00to8_pose.setOrigin(tf2::Vector3(0.0, 0.0, 0.0));
    link00to8_pose.setRotation(tf2::Quaternion(0, 0.707108, 0, 0.707105));
    tf2::Transform origin_pose;
    origin_pose.setOrigin(tf2::Vector3(goal.position.x, goal.position.y, goal.position.z));
    origin_pose.setRotation(tf2::Quaternion(goal.orientation.x, goal.orientation.y, goal.orientation.z, goal.orientation.w));
    tf2::Transform result_pose;
    result_pose = origin_pose * link00to8_pose;
    trajectory result;
    std::vector<geometry_msgs::msg::Pose> waypoints;
    geometry_msgs::msg::Pose goal2;
    if(goal_objects_[0].shape.type == rv_gpe::Type::BOTTLE)
    {
        goal2 = calnewpose_xyz(goal, x2_+0.01, y2_, z2_);
    }
    else
    {
        goal2 = calnewpose_xyz(goal, x2_, y2_, z2_);
    }
    // auto goal2 = calnewpose_xyz(goal, x2_, y2_, z2_);
    double delta_x = (goal2.position.x - goal.position.x)/4;
    double delta_y = (goal2.position.y - goal.position.y)/4;
    double delta_z = (goal2.position.z - goal.position.z)/4;
    // RCLCPP_INFO(node_->get_logger(), "delta_x is %f, delta_y is %f, delta_z is %f", delta_x, delta_y, delta_z);
    geometry_msgs::msg::Pose target_pose;
    target_pose.position.x = result_pose.getOrigin().getX();
    target_pose.position.y = result_pose.getOrigin().getY();
    target_pose.position.z = result_pose.getOrigin().getZ();
    target_pose.orientation.x = result_pose.getRotation().getX();
    target_pose.orientation.y = result_pose.getRotation().getY();
    target_pose.orientation.z = result_pose.getRotation().getZ();
    target_pose.orientation.w = result_pose.getRotation().getW();
    RCLCPP_INFO(node_->get_logger(), "target_pose position x is %f, y is %f, z is %f, orientation x is %f, y is %f, z is %f, w is %f", target_pose.position.x,
                target_pose.position.y, target_pose.position.z, target_pose.orientation.x, target_pose.orientation.y, target_pose.orientation.z, target_pose.orientation.w);
    waypoints.push_back(target_pose);            
    for(int i = 0; i < 3; i++)
    {
        target_pose.position.x += delta_x;
        target_pose.position.y += delta_y;
        target_pose.position.z += delta_z;
        waypoints.push_back(target_pose);
        RCLCPP_INFO(node_->get_logger(), "target_pose position x is %f, y is %f, z is %f, orientation x is %f, y is %f, z is %f, w is %f", target_pose.position.x,
                target_pose.position.y, target_pose.position.z, target_pose.orientation.x, target_pose.orientation.y, target_pose.orientation.z, target_pose.orientation.w);
    }
    target_pose.position.x = goal2.position.x;
    target_pose.position.y = goal2.position.y;
    target_pose.position.z = goal2.position.z;
    RCLCPP_INFO(node_->get_logger(), "target_pose position x is %f, y is %f, z is %f, orientation x is %f, y is %f, z is %f, w is %f", target_pose.position.x,
                target_pose.position.y, target_pose.position.z, target_pose.orientation.x, target_pose.orientation.y, target_pose.orientation.z, target_pose.orientation.w);
    waypoints.push_back(target_pose);
    moveit_msgs::msg::RobotTrajectory trajectory;
    const double jump_threshold = 0.0;
    const double eef_step = 0.01;
    double fraction = 0.0;
    int maxtries = 30;   
    int attempts = 0;
    auto begin_time = std::chrono::steady_clock::now();
    std::chrono::seconds::rep elapsed_seconds = 0;
    moveit::core::RobotModelConstPtr kinematic_model_const = kinematic_model_;
    robot_trajectory::RobotTrajectory robot_trajectory(kinematic_model_const, "arm");
    // const moveit::core::JointModelGroup* joint_model_group = current_state->getJointModelGroup("arm");
    // current_state->setFromIK(joint_model_group, waypoints[0]);
    // move_group_->setStartState(*current_state);
    while(fraction < 1.0 && attempts < maxtries && elapsed_seconds < max_plan_time_)
    {
        // fraction = move_group_->computeCartesianPath(waypoints, eef_step, jump_threshold, trajectory, false);
        fraction = move_group_->computeCartesianPath(waypoints, eef_step, jump_threshold, trajectory, false);
        attempts++;
        auto now_time = std::chrono::steady_clock::now();
        elapsed_seconds = std::chrono::duration_cast<std::chrono::seconds>(now_time - begin_time).count();
        RCLCPP_INFO(node_->get_logger(), "compute time is %d", elapsed_seconds);
        if(attempts % 10 == 0)
            RCLCPP_INFO(node_->get_logger(), "Still trying after %d attempts...", attempts);
    }
    if(trajectory.joint_trajectory.points.empty())
        return false;
    RCLCPP_INFO(node_->get_logger(), "2nd plan (Cartesian path) (%.2f%% achieved)", fraction * 100.0);
    RCLCPP_INFO(node_->get_logger(), "joint_names number is %d, points number is %d, positions number is %d", trajectory.joint_trajectory.joint_names.size(),
                trajectory.joint_trajectory.points.size(), trajectory.joint_trajectory.points[0].positions.size());
    
    // int jointsnum = trajectory.joint_trajectory.points.size();
    // auto delta_joint = abs(trajectory.joint_trajectory.points[jointsnum - 1].positions[0] - trajectory.joint_trajectory.points[0].positions[0]);
    std::vector<geometry_msgs::msg::Pose> poses = convertTrajectoryToPoses(trajectory, kinematic_state_, "Link00");
    float distance = euclideanDistancexyz(goal, goal2);
    // if(trajectory.joint_trajectory.points.size() > 80 || delta_joint > 1 || fraction < 1.0)
    if(!arePosesCollinear(poses, distance) || fraction < 1.0)
    {
        RCLCPP_INFO(node_->get_logger(), "straight trajectory is Unexpected!!!");
        move_group_->setStartStateToCurrentState();
        return false;
    }
    else
    {
        waypoints.clear();
        poses.clear();
        attempts = 0;
        fraction = 0.0;
        elapsed_seconds = 0;
        auto goal3 = calnewpose_xyz(goal2, x3_, y3_, z3_);
        origin_pose.setOrigin(tf2::Vector3(goal2.position.x, goal2.position.y, goal2.position.z));
        origin_pose.setRotation(tf2::Quaternion(goal2.orientation.x, goal2.orientation.y, goal2.orientation.z, goal2.orientation.w));
        result_pose = origin_pose * link00to8_pose;
        delta_x = (goal3.position.x - goal2.position.x)/4;
        delta_y = (goal3.position.y - goal2.position.y)/4;
        delta_z = (goal3.position.z - goal2.position.z)/4;
        target_pose.position.x = result_pose.getOrigin().getX();
        target_pose.position.y = result_pose.getOrigin().getY();
        target_pose.position.z = result_pose.getOrigin().getZ();
        target_pose.orientation.x = result_pose.getRotation().getX();
        target_pose.orientation.y = result_pose.getRotation().getY();
        target_pose.orientation.z = result_pose.getRotation().getZ();
        target_pose.orientation.w = result_pose.getRotation().getW();
        waypoints.push_back(target_pose);            
        RCLCPP_INFO(node_->get_logger(), "target_pose position x is %f, y is %f, z is %f, orientation x is %f, y is %f, z is %f, w is %f", target_pose.position.x,
                target_pose.position.y, target_pose.position.z, target_pose.orientation.x, target_pose.orientation.y, target_pose.orientation.z, target_pose.orientation.w);
        for(int i = 0; i < 3; i++)
        {
            target_pose.position.x += delta_x;
            target_pose.position.y += delta_y;
            target_pose.position.z += delta_z;
            waypoints.push_back(target_pose);
            RCLCPP_INFO(node_->get_logger(), "target_pose position x is %f, y is %f, z is %f, orientation x is %f, y is %f, z is %f, w is %f", target_pose.position.x,
                    target_pose.position.y, target_pose.position.z, target_pose.orientation.x, target_pose.orientation.y, target_pose.orientation.z, target_pose.orientation.w);
        }
        target_pose.position.x = goal3.position.x;
        target_pose.position.y = goal3.position.y;
        target_pose.position.z = goal3.position.z;
        RCLCPP_INFO(node_->get_logger(), "target_pose position x is %f, y is %f, z is %f, orientation x is %f, y is %f, z is %f, w is %f", target_pose.position.x,
                    target_pose.position.y, target_pose.position.z, target_pose.orientation.x, target_pose.orientation.y, target_pose.orientation.z, target_pose.orientation.w);
        waypoints.push_back(target_pose);
        // moveit::core::RobotStatePtr current_state = move_group_->getCurrentState(3.0);
        // const moveit::core::JointModelGroup* joint_model_group = current_state->getJointModelGroup("arm");
        // current_state->setFromIK(joint_model_group, waypoints[0]);
        moveit::core::RobotStatePtr reference_state = move_group_->getCurrentState(3.0);
        robot_trajectory.setRobotTrajectoryMsg(*reference_state, trajectory);
        RCLCPP_INFO(node_->get_logger(), "Sucessfully get robot_trajectory");
        if (robot_trajectory.empty())
        {
            RCLCPP_ERROR(node_->get_logger(), "Robot trajectory is empty");
        }
        else
        {
            try{
                // current_state = robot_trajectory.getLastWayPointPtr();
                auto current_state = robot_trajectory.getLastWayPoint();
                // moveit::core::RobotStatePtr current_state(new moveit::core::RobotState(robot_trajectory.getLastWayPoint()));
                RCLCPP_INFO(node_->get_logger(), "new robot state");
                move_group_->setStartState(current_state);
                RCLCPP_INFO(node_->get_logger(), "set robot state");
            }
            catch (const std::exception& e) {
                std::cerr << "Exception caught: " << e.what() << std::endl;
            }
        }
        moveit_msgs::msg::RobotTrajectory trajectory2;
        begin_time = std::chrono::steady_clock::now();
        while(fraction < 1.0 && attempts < maxtries && elapsed_seconds < max_plan_time_)
        {
            // fraction = move_group_->computeCartesianPath(waypoints, eef_step, jump_threshold, trajectory, false);
            fraction = move_group_->computeCartesianPath(waypoints, eef_step, jump_threshold, trajectory2, false);
            attempts++;
            auto now_time = std::chrono::steady_clock::now();
            elapsed_seconds = std::chrono::duration_cast<std::chrono::seconds>(now_time - begin_time).count();
            if(attempts % 10 == 0)
                RCLCPP_INFO(node_->get_logger(), "Still trying after %d attempts...", attempts);
        }
        RCLCPP_INFO(node_->get_logger(), "3rd plan (Cartesian path) (%.2f%% achieved)", fraction * 100.0);
        RCLCPP_INFO(node_->get_logger(), "joint_names number is %d, points number is %d, positions number is %d", trajectory2.joint_trajectory.joint_names.size(),
                    trajectory2.joint_trajectory.points.size(), trajectory2.joint_trajectory.points[0].positions.size());
        
        // jointsnum = trajectory2.joint_trajectory.points.size();
        // delta_joint = abs(trajectory2.joint_trajectory.points[jointsnum - 1].positions[0] - trajectory2.joint_trajectory.points[0].positions[0]);
        poses = convertTrajectoryToPoses(trajectory2, kinematic_state_, "Link00");
        distance = euclideanDistancexyz(goal2, goal3);
        // if(trajectory2.joint_trajectory.points.size() > 80 || delta_joint > 1 || fraction < 1.0)
        if(!arePosesCollinear(poses, distance) || fraction < 1.0)
        {
            RCLCPP_INFO(node_->get_logger(), "straight trajectory is Unexpected!!!");
            move_group_->setStartStateToCurrentState();
            return false;
        }
        else
        {
            waypoints.clear();
            poses.clear();
            attempts = 0;
            fraction = 0.0;
            elapsed_seconds = 0;
            auto goal4 = calnewpose_xyz(goal3, x4_, y4_, z4_);
            origin_pose.setOrigin(tf2::Vector3(goal3.position.x, goal3.position.y, goal3.position.z));
            origin_pose.setRotation(tf2::Quaternion(goal3.orientation.x, goal3.orientation.y, goal3.orientation.z, goal3.orientation.w));
            result_pose = origin_pose * link00to8_pose;
            delta_x = (goal4.position.x - goal3.position.x)/4;
            delta_y = (goal4.position.y - goal3.position.y)/4;
            delta_z = (goal4.position.z - goal3.position.z)/4;
            target_pose.position.x = result_pose.getOrigin().getX();
            target_pose.position.y = result_pose.getOrigin().getY();
            target_pose.position.z = result_pose.getOrigin().getZ();
            target_pose.orientation.x = result_pose.getRotation().getX();
            target_pose.orientation.y = result_pose.getRotation().getY();
            target_pose.orientation.z = result_pose.getRotation().getZ();
            target_pose.orientation.w = result_pose.getRotation().getW();
            waypoints.push_back(target_pose);          
            RCLCPP_INFO(node_->get_logger(), "target_pose position x is %f, y is %f, z is %f, orientation x is %f, y is %f, z is %f, w is %f", target_pose.position.x,
                target_pose.position.y, target_pose.position.z, target_pose.orientation.x, target_pose.orientation.y, target_pose.orientation.z, target_pose.orientation.w);  
            for(int i = 0; i < 3; i++)
            {
                target_pose.position.x += delta_x;
                target_pose.position.y += delta_y;
                target_pose.position.z += delta_z;
                waypoints.push_back(target_pose);
                RCLCPP_INFO(node_->get_logger(), "target_pose position x is %f, y is %f, z is %f, orientation x is %f, y is %f, z is %f, w is %f", target_pose.position.x,
                        target_pose.position.y, target_pose.position.z, target_pose.orientation.x, target_pose.orientation.y, target_pose.orientation.z, target_pose.orientation.w);
            }
            target_pose.position.x = goal4.position.x;
            target_pose.position.y = goal4.position.y;
            target_pose.position.z = goal4.position.z;
            RCLCPP_INFO(node_->get_logger(), "target_pose position x is %f, y is %f, z is %f, orientation x is %f, y is %f, z is %f, w is %f", target_pose.position.x,
                        target_pose.position.y, target_pose.position.z, target_pose.orientation.x, target_pose.orientation.y, target_pose.orientation.z, target_pose.orientation.w);
            waypoints.push_back(target_pose);
            moveit_msgs::msg::RobotTrajectory trajectory3;
            begin_time = std::chrono::steady_clock::now();
            // moveit::core::RobotStatePtr current_state = move_group_->getCurrentState(3.0);
            // const moveit::core::JointModelGroup* joint_model_group = current_state->getJointModelGroup("arm");
            // current_state->setFromIK(joint_model_group, waypoints[0]);
            robot_trajectory.clear();
            robot_trajectory.setRobotTrajectoryMsg(*reference_state, trajectory2);
            RCLCPP_INFO(node_->get_logger(), "Sucessfully get robot_trajectory");
            if (robot_trajectory.empty())
            {
                RCLCPP_ERROR(node_->get_logger(), "Robot trajectory is empty");
            }
            else
            {
                try{
                    auto current_state2 = robot_trajectory.getLastWayPoint();
                    RCLCPP_INFO(node_->get_logger(), "new robot state");
                    move_group_->setStartState(current_state2);
                    RCLCPP_INFO(node_->get_logger(), "set robot state");
                }
                catch (const std::exception& e) {
                    std::cerr << "Exception caught: " << e.what() << std::endl;
                }
            }
            while(fraction < 1.0 && attempts < maxtries && elapsed_seconds < max_plan_time_)
            {
                // fraction = move_group_->computeCartesianPath(waypoints, eef_step, jump_threshold, trajectory, false);
                fraction = move_group_->computeCartesianPath(waypoints, eef_step, jump_threshold, trajectory3, false);
                attempts++;
                auto now_time = std::chrono::steady_clock::now();
                elapsed_seconds = std::chrono::duration_cast<std::chrono::seconds>(now_time - begin_time).count();
                if(attempts % 10 == 0)
                    RCLCPP_INFO(node_->get_logger(), "Still trying after %d attempts...", attempts);
            }
            RCLCPP_INFO(node_->get_logger(), "4st plan (Cartesian path) (%.2f%% achieved)", fraction * 100.0);
            RCLCPP_INFO(node_->get_logger(), "joint_names number is %d, points number is %d, positions number is %d", trajectory3.joint_trajectory.joint_names.size(),
                        trajectory3.joint_trajectory.points.size(), trajectory3.joint_trajectory.points[0].positions.size());
            
            // jointsnum = trajectory3.joint_trajectory.points.size();
            // delta_joint = abs(trajectory3.joint_trajectory.points[jointsnum - 1].positions[0] - trajectory3.joint_trajectory.points[0].positions[0]);
            poses = convertTrajectoryToPoses(trajectory3, kinematic_state_, "Link00");
            distance = euclideanDistancexyz(goal3, goal4);
            // if(trajectory3.joint_trajectory.points.size() > 80 || delta_joint > 1 || fraction < 1.0)
            if(!arePosesCollinear(poses, distance) || fraction < 1.0)
            {
                RCLCPP_INFO(node_->get_logger(), "straight trajectory is Unexpected!!!");
                move_group_->setStartStateToCurrentState();
                return false;
            }
            else
            {
                move_group_->setStartStateToCurrentState();
                return true;
            }
        }
    }
}

trajectory RetailManipulator::gotoDestinationAsyncCartesianPath(geometry_msgs::msg::Pose goal, geometry_msgs::msg::Pose goal2, std::string process, bool obstacle_avoidance, float max_fraction)
{
    tf2::Transform link00to8_pose;
    link00to8_pose.setOrigin(tf2::Vector3(0.0, 0.0, 0.0));
    link00to8_pose.setRotation(tf2::Quaternion(0, 0.707108, 0, 0.707105));
    tf2::Transform origin_pose;
    origin_pose.setOrigin(tf2::Vector3(goal.position.x, goal.position.y, goal.position.z));
    origin_pose.setRotation(tf2::Quaternion(goal.orientation.x, goal.orientation.y, goal.orientation.z, goal.orientation.w));
    tf2::Transform result_pose;
    result_pose = origin_pose * link00to8_pose;
    trajectory result;
    std::vector<geometry_msgs::msg::Pose> waypoints;
    
    double delta_x = (goal2.position.x - goal.position.x)/4;
    double delta_y = (goal2.position.y - goal.position.y)/4;
    double delta_z = (goal2.position.z - goal.position.z)/4;
    RCLCPP_INFO(node_->get_logger(), "delta_x is %f, delta_y is %f, delta_z is %f", delta_x, delta_y, delta_z);
    geometry_msgs::msg::Pose target_pose;
    target_pose.position.x = result_pose.getOrigin().getX();
    target_pose.position.y = result_pose.getOrigin().getY();
    target_pose.position.z = result_pose.getOrigin().getZ();
    target_pose.orientation.x = result_pose.getRotation().getX();
    target_pose.orientation.y = result_pose.getRotation().getY();
    target_pose.orientation.z = result_pose.getRotation().getZ();
    target_pose.orientation.w = result_pose.getRotation().getW();
    RCLCPP_INFO(node_->get_logger(), "target_pose position x is %f, y is %f, z is %f, orientation x is %f, y is %f, z is %f, w is %f", target_pose.position.x,
                target_pose.position.y, target_pose.position.z, target_pose.orientation.x, target_pose.orientation.y, target_pose.orientation.z, target_pose.orientation.w);
    waypoints.push_back(target_pose);            
    for(int i = 0; i < 3; i++)
    {
        target_pose.position.x += delta_x;
        target_pose.position.y += delta_y;
        target_pose.position.z += delta_z;
        waypoints.push_back(target_pose);
        RCLCPP_INFO(node_->get_logger(), "target_pose position x is %f, y is %f, z is %f, orientation x is %f, y is %f, z is %f, w is %f", target_pose.position.x,
                target_pose.position.y, target_pose.position.z, target_pose.orientation.x, target_pose.orientation.y, target_pose.orientation.z, target_pose.orientation.w);
    }
    target_pose.position.x = goal2.position.x;
    target_pose.position.y = goal2.position.y;
    target_pose.position.z = goal2.position.z;
    RCLCPP_INFO(node_->get_logger(), "target_pose position x is %f, y is %f, z is %f, orientation x is %f, y is %f, z is %f, w is %f", target_pose.position.x,
                target_pose.position.y, target_pose.position.z, target_pose.orientation.x, target_pose.orientation.y, target_pose.orientation.z, target_pose.orientation.w);
    waypoints.push_back(target_pose);
    moveit_msgs::msg::RobotTrajectory final_trajectory;
    int count = 0;
    while(count < 2)
    {
        // Cartesian Path
        moveit_msgs::msg::RobotTrajectory trajectory;
        const double jump_threshold = 0.0;
        const double eef_step = 0.01;
        double fraction = 0.0;
        int maxtries = 30;   
        int attempts = 0;
        while(fraction < 1.0 && attempts < maxtries)
        {
            // fraction = move_group_->computeCartesianPath(waypoints, eef_step, jump_threshold, trajectory, false);
            fraction = move_group_->computeCartesianPath(waypoints, eef_step, jump_threshold, trajectory, obstacle_avoidance);
            attempts++;
            
            if(attempts % 10 == 0)
                RCLCPP_INFO(node_->get_logger(), "Still trying after %d attempts...", attempts);
        }
        RCLCPP_INFO(node_->get_logger(), "Visualizing %s plan (Cartesian path) (%.2f%% achieved)", process.c_str(), fraction * 100.0);
        RCLCPP_INFO(node_->get_logger(), "joint_names number is %d, points number is %d, positions number is %d", trajectory.joint_trajectory.joint_names.size(),
                    trajectory.joint_trajectory.points.size(), trajectory.joint_trajectory.points[0].positions.size());
        
        int jointsnum = trajectory.joint_trajectory.points.size();
        for(int i = 0; i < trajectory.joint_trajectory.joint_names.size(); i++)
        {
            RCLCPP_INFO(node_->get_logger(), "current joint:");
            for(int j = 0; j < trajectory.joint_trajectory.points.size(); j++)
            {
                RCLCPP_INFO(node_->get_logger(), "joint name: %s: position is %f, velocity is %f,  acceleration is %f", 
                    trajectory.joint_trajectory.joint_names[i].c_str(), trajectory.joint_trajectory.points[j].positions[i],
                    trajectory.joint_trajectory.points[j].velocities[j], trajectory.joint_trajectory.points[j].accelerations[i]);
            }
        }
        // auto delta_joint = abs(trajectory.joint_trajectory.points[jointsnum - 1].positions[0] - trajectory.joint_trajectory.points[0].positions[0]);
        std::vector<geometry_msgs::msg::Pose> poses = convertTrajectoryToPoses(trajectory, kinematic_state_, "Link00");
        // if(trajectory.joint_trajectory.points.size() > 80 || delta_joint > 1 || fraction < max_fraction)
        float threshold = euclideanDistancexyz(goal, goal2);
        if(!arePosesCollinear(poses, threshold) || fraction < max_fraction)
        {
            RCLCPP_INFO(node_->get_logger(), "straight trajectory is Unexpected!!!");
            result = trajectory::UNEXPECTED_TRAJ;
            count++;
            waypoints.clear();
            delta_x = (goal2.position.x - goal.position.x)/2;
            delta_y = (goal2.position.y - goal.position.y)/2;
            delta_z = (goal2.position.z - goal.position.z)/2;
            target_pose.position.x = result_pose.getOrigin().getX();
            target_pose.position.y = result_pose.getOrigin().getY();
            target_pose.position.z = result_pose.getOrigin().getZ();
            target_pose.orientation.x = result_pose.getRotation().getX();
            target_pose.orientation.y = result_pose.getRotation().getY();
            target_pose.orientation.z = result_pose.getRotation().getZ();
            target_pose.orientation.w = result_pose.getRotation().getW();
            RCLCPP_INFO(node_->get_logger(), "target_pose position x is %f, y is %f, z is %f, orientation x is %f, y is %f, z is %f, w is %f", target_pose.position.x,
                        target_pose.position.y, target_pose.position.z, target_pose.orientation.x, target_pose.orientation.y, target_pose.orientation.z, target_pose.orientation.w);
            waypoints.push_back(target_pose);            
            for(int i = 0; i < 1; i++)
            {
                target_pose.position.x += delta_x;
                target_pose.position.y += delta_y;
                target_pose.position.z += delta_z;
                waypoints.push_back(target_pose);
                RCLCPP_INFO(node_->get_logger(), "target_pose position x is %f, y is %f, z is %f, orientation x is %f, y is %f, z is %f, w is %f", target_pose.position.x,
                        target_pose.position.y, target_pose.position.z, target_pose.orientation.x, target_pose.orientation.y, target_pose.orientation.z, target_pose.orientation.w);
            }
            target_pose.position.x = goal2.position.x;
            target_pose.position.y = goal2.position.y;
            target_pose.position.z = goal2.position.z;
            RCLCPP_INFO(node_->get_logger(), "target_pose position x is %f, y is %f, z is %f, orientation x is %f, y is %f, z is %f, w is %f", target_pose.position.x,
                        target_pose.position.y, target_pose.position.z, target_pose.orientation.x, target_pose.orientation.y, target_pose.orientation.z, target_pose.orientation.w);
            waypoints.push_back(target_pose);
        }
        else
        {
            final_trajectory = trajectory;
            break;
        }
    }     
    if(count == 3)
    {
        return result;
    }

    auto before_execute = move_group_->getCurrentPose();
    auto res = move_group_->execute(final_trajectory);
    auto after_execute = move_group_->getCurrentPose();
    if(res == moveit::core::MoveItErrorCode::TIMED_OUT)
    {
        detailed_info = detailInfo::MOVEIT_TIMED_OUT;
        // do sth to try again, maybe change some angle
        result = trajectory::TIMED_OUT;
    }
    else if(res == moveit::core::MoveItErrorCode::SUCCESS)
    {
        if(successfully_execute(before_execute.pose, after_execute.pose))
        {
            result = trajectory::MOVE_SUCCESS;
        }
        else
        {
            result = trajectory::EXECUTE_FAIL;
        }
    }
    else
    {
        detailed_info = detailInfo::MOVEIT_EXECUTE_FAIL;
        result = trajectory::EXECUTE_FAIL;
    }
    return result;
}


std::vector<GoalObject>::iterator RetailManipulator::getObjectById(int objId)
{
    auto it = std::find_if(goal_objects_.begin(), goal_objects_.end(), [objId] (GoalObject j) { return j.objId == objId; }); 
    return it;
}

float RetailManipulator::euclideanDistance(const geometry_msgs::msg::Pose& pose) 
{
    return std::sqrt(pose.position.x * pose.position.x + 
                     pose.position.y * pose.position.y);
}

float RetailManipulator::euclideanDistancexyz(const geometry_msgs::msg::Pose& pose) 
{
    return std::sqrt(pose.position.x * pose.position.x + 
                     pose.position.y * pose.position.y +
                     pose.position.z * pose.position.z);
}

float RetailManipulator::euclideanDistancexyz(const geometry_msgs::msg::Pose& pose1, const geometry_msgs::msg::Pose& pose2) 
{
    return std::sqrt((pose1.position.x-pose2.position.x) * (pose1.position.x-pose2.position.x) + 
                     (pose1.position.y-pose2.position.y) * (pose1.position.y-pose2.position.y) +
                     (pose1.position.z-pose2.position.z) * (pose1.position.z-pose2.position.z));
}

bool RetailManipulator::mycompare(GoalObject a, GoalObject b)
{
    if (a.floor_ != b.floor_) {
        // Sort by FLOOR, SECOND_FLOOR first, FIRST_FLOOR second, THIRD_FLOOR last.
        return a.floor_ == SECOND_FLOOR || (a.floor_ == FIRST_FLOOR && b.floor_ == THIRD_FLOOR);
    } else {
        // When floors are the same, they are sorted by Euclidean distance, with the smaller distance coming first
        return euclideanDistance(a.GoalPos) < euclideanDistance(b.GoalPos);
    }
}

void RetailManipulator::setArmTransformStamped()
{
    try{
        armTransformStamped = tf_buffer_.lookupTransform("map", "arm_base_link",
                                                rclcpp::Time(0), rclcpp::Duration(1,0));
    }
    catch (tf2::TransformException& ex){
        RCLCPP_ERROR(node_->get_logger(), "%s",ex.what());
    }
    RCLCPP_INFO(node_->get_logger(), "armTransformStamped transform x is %f", armTransformStamped.transform.translation.x);
    RCLCPP_INFO(node_->get_logger(), "armTransformStamped transform y is %f", armTransformStamped.transform.translation.y);
    RCLCPP_INFO(node_->get_logger(), "armTransformStamped transform z is %f", armTransformStamped.transform.translation.z);
    RCLCPP_INFO(node_->get_logger(), "armTransformStamped orientation x is %f", armTransformStamped.transform.rotation.x);
    RCLCPP_INFO(node_->get_logger(), "armTransformStamped orientation y is %f", armTransformStamped.transform.rotation.y);
    RCLCPP_INFO(node_->get_logger(), "armTransformStamped orientation z is %f", armTransformStamped.transform.rotation.z);
    RCLCPP_INFO(node_->get_logger(), "armTransformStamped orientation w is %f", armTransformStamped.transform.rotation.w);
}

void RetailManipulator::convertObjectPose(geometry_msgs::msg::Pose map_pose)
{
    try{
        mapTransformStamped = tf_buffer_.lookupTransform("arm_base_link", "map",
                                                rclcpp::Time(0), rclcpp::Duration(1,0));
    }
    catch (tf2::TransformException& ex){
        RCLCPP_ERROR(node_->get_logger(), "%s",ex.what());
    }
    RCLCPP_INFO(node_->get_logger(), "mapTransformStamped transform x is %f", mapTransformStamped.transform.translation.x);
    RCLCPP_INFO(node_->get_logger(), "mapTransformStamped transform y is %f", mapTransformStamped.transform.translation.y);
    RCLCPP_INFO(node_->get_logger(), "mapTransformStamped transform z is %f", mapTransformStamped.transform.translation.z);
    RCLCPP_INFO(node_->get_logger(), "mapTransformStamped orientation x is %f", mapTransformStamped.transform.rotation.x);
    RCLCPP_INFO(node_->get_logger(), "mapTransformStamped orientation y is %f", mapTransformStamped.transform.rotation.y);
    RCLCPP_INFO(node_->get_logger(), "mapTransformStamped orientation z is %f", mapTransformStamped.transform.rotation.z);
    RCLCPP_INFO(node_->get_logger(), "mapTransformStamped orientation w is %f", mapTransformStamped.transform.rotation.w);
    tf2::doTransform(map_pose, object_pose_, mapTransformStamped);
    RCLCPP_INFO(node_->get_logger(), "object_pose_ in arm_base_link x %f, y %f, z %f, orientation x is %f, y is %f, z is %f",
                object_pose_.position.x, object_pose_.position.y, object_pose_.position.z, object_pose_.orientation.x, object_pose_.orientation.y,
                object_pose_.orientation.z, object_pose_.orientation.w);
        
}

bool RetailManipulator::readJointsFromYaml(std::string path)
{
    YAML::Node config = YAML::LoadFile(path);
    // read joints
    release_joints.push_back(config["release_joints"]["joint1"].as<double>());
    release_joints.push_back(config["release_joints"]["joint2"].as<double>());
    release_joints.push_back(config["release_joints"]["joint3"].as<double>());
    release_joints.push_back(config["release_joints"]["joint4"].as<double>());
    release_joints.push_back(config["release_joints"]["joint5"].as<double>());
    release_joints.push_back(config["release_joints"]["joint6"].as<double>());
    standby_joints.push_back(config["standby_joints"]["joint1"].as<double>());
    standby_joints.push_back(config["standby_joints"]["joint2"].as<double>());
    standby_joints.push_back(config["standby_joints"]["joint3"].as<double>());
    standby_joints.push_back(config["standby_joints"]["joint4"].as<double>());
    standby_joints.push_back(config["standby_joints"]["joint5"].as<double>());
    standby_joints.push_back(config["standby_joints"]["joint6"].as<double>());
    scan_first_floor_joints.push_back(config["scan_first_floor_joints"]["joint1"].as<double>());
    scan_first_floor_joints.push_back(config["scan_first_floor_joints"]["joint2"].as<double>());
    scan_first_floor_joints.push_back(config["scan_first_floor_joints"]["joint3"].as<double>());
    scan_first_floor_joints.push_back(config["scan_first_floor_joints"]["joint4"].as<double>());
    scan_first_floor_joints.push_back(config["scan_first_floor_joints"]["joint5"].as<double>());
    scan_first_floor_joints.push_back(config["scan_first_floor_joints"]["joint6"].as<double>());
    scan_second_floor_joints.push_back(config["scan_second_floor_joints"]["joint1"].as<double>());
    scan_second_floor_joints.push_back(config["scan_second_floor_joints"]["joint2"].as<double>());
    scan_second_floor_joints.push_back(config["scan_second_floor_joints"]["joint3"].as<double>());
    scan_second_floor_joints.push_back(config["scan_second_floor_joints"]["joint4"].as<double>());
    scan_second_floor_joints.push_back(config["scan_second_floor_joints"]["joint5"].as<double>());
    scan_second_floor_joints.push_back(config["scan_second_floor_joints"]["joint6"].as<double>());
    scan_third_floor_joints.push_back(config["scan_third_floor_joints"]["joint1"].as<double>());
    scan_third_floor_joints.push_back(config["scan_third_floor_joints"]["joint2"].as<double>());
    scan_third_floor_joints.push_back(config["scan_third_floor_joints"]["joint3"].as<double>());
    scan_third_floor_joints.push_back(config["scan_third_floor_joints"]["joint4"].as<double>());
    scan_third_floor_joints.push_back(config["scan_third_floor_joints"]["joint5"].as<double>());
    scan_third_floor_joints.push_back(config["scan_third_floor_joints"]["joint6"].as<double>());
    return true;
}

bool RetailManipulator::readParamFromYaml(std::string path)
{
    YAML::Node config = YAML::LoadFile(path);
    // read params
    x1_ = config["grasp_param"]["x1"].as<float>();
    y1_ = config["grasp_param"]["y1"].as<float>();
    z1_ = config["grasp_param"]["z1"].as<float>();
    x2_ = config["grasp_param"]["x2"].as<float>();
    y2_ = config["grasp_param"]["y2"].as<float>();
    z2_ = config["grasp_param"]["z2"].as<float>();
    x3_ = config["grasp_param"]["x3"].as<float>();
    y3_ = config["grasp_param"]["y3"].as<float>();
    z3_ = config["grasp_param"]["z3"].as<float>();
    x4_ = config["grasp_param"]["x4"].as<float>();
    y4_ = config["grasp_param"]["y4"].as<float>();
    z4_ = config["grasp_param"]["z4"].as<float>();
    robot_base_length_ = config["robot_base"]["length"].as<float>();
    robot_base_width_ = config["robot_base"]["width"].as<float>();
    robot_base_height_ = config["robot_base"]["height"].as<float>();
    release_box_length_ = config["release_box"]["length"].as<float>();
    release_box_width_ = config["release_box"]["width"].as<float>();
    release_box_height_ = config["release_box"]["height"].as<float>();
    first_floor_bottom_height_ = config["height_param"]["first_floor_bottom_height"].as<float>();
    second_floor_bottom_height_ = config["height_param"]["second_floor_bottom_height"].as<float>();
    third_floor_bottom_height_ = config["height_param"]["third_floor_bottom_height"].as<float>();
    RCLCPP_INFO(node_->get_logger(), "params inited");
    try { 
        bool dbg_flag = config["dbg_param"]["save_img"].as<bool>();
        RCLCPP_INFO(node_->get_logger(), "dbg param inited");
        pose_estimator_->setDbgMotion(dbg_flag);
        RCLCPP_INFO(node_->get_logger(), "pose estimator dbg modtion start");
    } catch (const std::exception &e)
    {
        std::cout << e.what() << std::endl;
    }
    obstacle_avoidance_ = config["obstacle_avoidance"].as<bool>();
    if(config["gripper_type"].as<std::string>() == "softgripper")
    {
        gripper_type = gripperType::SOFTGRIPPER;
    }
    else if(config["gripper_type"].as<std::string>() == "hardgripper")
    {
        gripper_type = gripperType::HARDGRIPPER;
    }
    scan_times = config["scan_times"].as<std::string>();
    forced_grasp_height_ = config["forced_grasp_height"].as<float>();
    max_plan_time_ = config["attempts"]["max_plan_time"].as<int>();
    max_release_times_ = config["attempts"]["max_release_times"].as<int>();
    up_down_theta_ = config["scan_theta"]["up_down_theta"].as<float>();
    left_right_theta_ = config["scan_theta"]["left_right_theta"].as<float>();
    actual_scan_theta_ = config["scan_theta"]["actual_scan_theta"].as<float>();
    transform_topic_name_ = config["point_cloud"]["transform_topic_name"].as<std::string>();
    enable_transform_ = config["point_cloud"]["enable_transform"].as<bool>();
    enable_escape_ = config["enable_escape"].as<bool>();
    first_floor_farthest_threshold_ = config["distance_filter"]["first_floor_farthest_threshold"].as<float>();
    first_floor_nearest_threshold_ = config["distance_filter"]["first_floor_nearest_threshold"].as<float>();
    second_floor_farthest_threshold_ = config["distance_filter"]["second_floor_farthest_threshold"].as<float>();
    second_floor_nearest_threshold_ = config["distance_filter"]["second_floor_nearest_threshold"].as<float>();
    item_obstacle_height_ = config["item_model_shape"]["item_obstacle_height"].as<float>();
    item_obstacle_radius_= config["item_model_shape"]["item_obstacle_radius"].as<float>();
    scan_obstacle_speed_ = config["speed_factor"]["scan_obstacle_speed"].as<float>();
    other_speed_ = config["speed_factor"]["other_speed"].as<float>();
    RCLCPP_INFO(node_->get_logger(), "configs loaded!");
    return true;
}

void RetailManipulator::update_start()
{
    update_running = true;
    update_thread = std::thread(&RetailManipulator::sort_object_list, this);
    update_thread.detach();
}

void RetailManipulator::update_stop()
{
    update_running = false;
}

// Function to calculate perpendicular quaternion orientation
tf2::Quaternion RetailManipulator::calculatePerpendicularOrientation(const tf2::Quaternion& lineOrientation, const tf2::Vector3 & point) 
{   
    // Convert quaternion to a 3x3 rotation matrix
    tf2::Matrix3x3 rotationMatrix(lineOrientation);

    // Extract the direction vector of the line from the rotation matrix
    tf2::Vector3 lineDirection = rotationMatrix.getColumn(0); // Assuming the line direction is along the x-axis
    RCLCPP_INFO(node_->get_logger(), "lineDirection x is %f, y is %f, z is %f", lineDirection.x(), lineDirection.y(), lineDirection.z());
    // Calculate the vector from the origin to the given point
    tf2::Vector3 pointDirection = point;

    // Calculate the cross product to get the perpendicular vector

    tf2::Vector3 perpendicularDirection = lineDirection.cross(tf2::Vector3(0, 0, 1));
    perpendicularDirection.normalize();
    RCLCPP_INFO(node_->get_logger(), "perpendicularDirection x is %f, y is %f, z is %f", perpendicularDirection.x(), perpendicularDirection.y(), perpendicularDirection.z());
    tf2::Vector3 toPoint = point - tf2::Vector3(0, 0, 0);
    RCLCPP_INFO(node_->get_logger(), "toPoint x is %f, y is %f, z is %f", toPoint.x(), toPoint.y(), toPoint.z());
    
    if(perpendicularDirection.dot(toPoint) < 0)
    {
        perpendicularDirection = -perpendicularDirection;
    }
    RCLCPP_INFO(node_->get_logger(), "perpendicularDirection x is %f, y is %f, z is %f", perpendicularDirection.x(), perpendicularDirection.y(), perpendicularDirection.z());
    
    // Create a quaternion from the perpendicular direction
    tf2::Quaternion perpendicularOrientation;
    perpendicularOrientation.setRPY(0, 0, atan2(perpendicularDirection.y(), perpendicularDirection.x()));

    return perpendicularOrientation;
}

void RetailManipulator::transformTowardsGoods(geometry_msgs::msg::Pose & goods_arm_pose)
{
    // tf2::Quaternion goods_quater_tomap = calculatePerpendicularOrientation(tf2::Quaternion(goods_map_pose.orientation.x, goods_map_pose.orientation.y, goods_map_pose.orientation.z, goods_map_pose.orientation.w), 
    //         tf2::Vector3(goods_arm_pose.position.x, goods_arm_pose.position.y, goods_arm_pose.position.z));
    tf2::Quaternion goods_quater_tomap = calculatePerpendicularOrientation(tf2::Quaternion(goods_arm_pose.orientation.x, goods_arm_pose.orientation.y, goods_arm_pose.orientation.z, goods_arm_pose.orientation.w), 
            tf2::Vector3(goods_arm_pose.position.x, goods_arm_pose.position.y, goods_arm_pose.position.z));
    // tf2::Transform map_to_arm;
    // map_to_arm.setOrigin(tf2::Vector3(0.0, 0.0, 0.0));
    // map_to_arm.setRotation(tf2::Quaternion(mapTransformStamped.transform.rotation.x, mapTransformStamped.transform.rotation.y, mapTransformStamped.transform.rotation.z, mapTransformStamped.transform.rotation.w));
    // tf2::Transform goods_tomap;
    // goods_tomap.setOrigin(tf2::Vector3(0.0, 0.0, 0.0));
    // goods_tomap.setRotation(goods_quater_tomap);
    // tf2::Transform result_pose;
    // result_pose = map_to_arm * goods_tomap;
    pose_estimator_->setApproximateOrientation(goods_quater_tomap);
}

void RetailManipulator::sort_object_list()
{
    while(update_running)
    { 
        std::map<int, Bottle> candidates;
        {
            std::lock_guard<std::mutex> lk(pose_estimator_->bottles_mtx);
            candidates = pose_estimator_->bottles;
        }

        for (unsigned int i = 0; i < candidates.size(); i++)
        {
            if (candidates[i].classification == object_type_)
            {
                if (goal_objects_.empty())
                {
                    GoalObject currentObj;
                    currentObj.objId = i;
                    currentObj.classification = candidates[i].classification;
                    currentObj.GoalPos = candidates[i].pose;
                    currentObj.confidence = candidates[i].confidence;
                    currentObj.x1 = candidates[i].x1;
                    currentObj.x2 = candidates[i].x2;
                    currentObj.y1 = candidates[i].y1;
                    currentObj.y2 = candidates[i].y2;
                    currentObj.shape = candidates[i].shape;
                    getObjectFloor(currentObj);
                    // currentObj.GoalPos.position.z += 0.0125;
                    if(currentObj.floor_ == FIRST_FLOOR)
                        currentObj.GoalPos.position.z = first_floor_bottom_height_ + forced_grasp_height_;
                    else if(currentObj.floor_ == SECOND_FLOOR)
                        currentObj.GoalPos.position.z = second_floor_bottom_height_ + forced_grasp_height_;
                    RCLCPP_INFO(node_->get_logger(), "currentObj height is %f!", currentObj.GoalPos.position.z);
                    // here is a hardcoded rule: only first and second floors will be processed
                    if (currentObj.floor_ == FIRST_FLOOR || currentObj.floor_ == SECOND_FLOOR)
                    {
                        if(euclideanDistancexyz(currentObj.GoalPos) > first_floor_nearest_threshold_ && euclideanDistancexyz(currentObj.GoalPos) < first_floor_farthest_threshold_ && currentObj.floor_ == FIRST_FLOOR)
                            goal_objects_.push_back(currentObj);
                        else if(euclideanDistancexyz(currentObj.GoalPos) > second_floor_nearest_threshold_ && euclideanDistancexyz(currentObj.GoalPos) < second_floor_farthest_threshold_ && currentObj.floor_ == SECOND_FLOOR)
                            goal_objects_.push_back(currentObj);
                    }
                }
                else
                {
                    auto it = getObjectById(i);
                    if (it != goal_objects_.end()) // if current id object already in list
                    {
                        it->GoalPos = candidates[i].pose;
                        it->confidence = candidates[i].confidence;
                        it->x1 = candidates[i].x1;
                        it->x2 = candidates[i].x2;
                        it->y1 = candidates[i].y1;
                        it->y2 = candidates[i].y2;
                    }
                    else
                    {
                        GoalObject currentObj;
                        currentObj.objId = i;
                        currentObj.classification = candidates[i].classification;
                        currentObj.GoalPos = candidates[i].pose;
                        currentObj.confidence = candidates[i].confidence;
                        currentObj.x1 = candidates[i].x1;
                        currentObj.x2 = candidates[i].x2;
                        currentObj.y1 = candidates[i].y1;
                        currentObj.y2 = candidates[i].y2;
                        getObjectFloor(currentObj);
                        // currentObj.GoalPos.position.z += 0.0125;
                        if(currentObj.floor_ == FIRST_FLOOR)
                            currentObj.GoalPos.position.z = first_floor_bottom_height_ + forced_grasp_height_;
                        else if(currentObj.floor_ == SECOND_FLOOR)
                            currentObj.GoalPos.position.z = second_floor_bottom_height_ + forced_grasp_height_;
                        RCLCPP_INFO(node_->get_logger(), "currentObj height is %f!", currentObj.GoalPos.position.z);
                        // here is a hardcoded rule: only first and second floors will be processed
                        if (currentObj.floor_ == FIRST_FLOOR || currentObj.floor_ == SECOND_FLOOR)
                        {
                            if(euclideanDistancexyz(currentObj.GoalPos) > first_floor_nearest_threshold_ && euclideanDistancexyz(currentObj.GoalPos) < first_floor_farthest_threshold_ && currentObj.floor_ == FIRST_FLOOR)
                                goal_objects_.push_back(currentObj);
                            else if(euclideanDistancexyz(currentObj.GoalPos) > second_floor_nearest_threshold_ && euclideanDistancexyz(currentObj.GoalPos) < second_floor_farthest_threshold_ && currentObj.floor_ == SECOND_FLOOR)
                                goal_objects_.push_back(currentObj);
                        }
                    }
                }
            }
        }
        if (goal_objects_.empty())
            object_state = seen::NOT_SEEN;
        else
            object_state = seen::SEEN;
        // sort object list
        std::sort(goal_objects_.begin(), goal_objects_.end(), RetailManipulator::mycompare);
        for (int k = 0; k < goal_objects_.size(); k++)
        {
            RCLCPP_INFO(node_->get_logger(), "current object pose x %f, y %f, z %f, floor is %s, class is %s, id is %d, x1 is %d, y1 is %d, x2 is %d, y2 is %d",
                goal_objects_[k].GoalPos.position.x, goal_objects_[k].GoalPos.position.y, goal_objects_[k].GoalPos.position.z,
                floorEnumToString(goal_objects_[k].floor_).c_str(),
                goal_objects_[k].classification.c_str(), goal_objects_[k].objId, goal_objects_[k].x1, goal_objects_[k].y1, goal_objects_[k].x2, goal_objects_[k].y2);
        }

        if(object_state == seen::SEEN)
        {
            RCLCPP_INFO(node_->get_logger(), "object seen!");
            break;
        }
        else
            RCLCPP_INFO(node_->get_logger(), "object not seen!");
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    } 
}

bool RetailManipulator::add_groud_as_collision()
{
    moveit_msgs::msg::CollisionObject collision_object;
    collision_object.header.frame_id = move_group_->getPlanningFrame();
    collision_object.id = "groud";

    shape_msgs::msg::SolidPrimitive primitive;
    primitive.type = primitive.BOX;
    primitive.dimensions.resize(3);
    primitive.dimensions[primitive.BOX_X] = 2.0;
    primitive.dimensions[primitive.BOX_Y] = 2.0;
    primitive.dimensions[primitive.BOX_Z] = 0.2;

    geometry_msgs::msg::Pose robot_base_pose;
    robot_base_pose.position.x= 0;
    robot_base_pose.position.y= 0;
    robot_base_pose.position.z = -0.25;
    robot_base_pose.orientation.x = 0;
    robot_base_pose.orientation.y = 0;
    robot_base_pose.orientation.z = 1;
    robot_base_pose.orientation.w = 0;

    collision_object.primitives.push_back(primitive);
    collision_object.primitive_poses.push_back(robot_base_pose);
    collision_object.operation = collision_object.ADD;

    std::vector<moveit_msgs::msg::CollisionObject> collision_objects;
    collision_objects.push_back(collision_object);

    bool result = planning_scene_interface_.applyCollisionObjects(collision_objects);
    if(result)
    {
        RCLCPP_INFO(node_->get_logger(), "successfully add groud collision");
    }
    else
    {
        RCLCPP_INFO(node_->get_logger(), "fail to add groud collision");
    }
    return result;
}

bool RetailManipulator::add_robotBase_as_collision()
{
    moveit_msgs::msg::CollisionObject collision_object;
    collision_object.header.frame_id = move_group_->getPlanningFrame();
    collision_object.id = "robot_base_forarm";
    RCLCPP_INFO(node_->get_logger(), "moveit planning frame is %s", collision_object.header.frame_id.c_str());
    shape_msgs::msg::SolidPrimitive primitive;
    primitive.type = primitive.BOX;
    primitive.dimensions.resize(3);
    primitive.dimensions[primitive.BOX_X] = robot_base_length_;
    primitive.dimensions[primitive.BOX_Y] = robot_base_width_;
    primitive.dimensions[primitive.BOX_Z] = robot_base_height_;

    geometry_msgs::msg::Pose robot_base_pose;
    robot_base_pose.position.x= 0;
    robot_base_pose.position.y= 0;
    robot_base_pose.position.z = -robot_base_height_/2+0.01;
    robot_base_pose.orientation.x = 0;
    robot_base_pose.orientation.y = 0;
    robot_base_pose.orientation.z = 1;
    robot_base_pose.orientation.w = 0;

    collision_object.primitives.push_back(primitive);
    collision_object.primitive_poses.push_back(robot_base_pose);
    collision_object.operation = collision_object.ADD;

    std::vector<moveit_msgs::msg::CollisionObject> collision_objects;
    collision_objects.push_back(collision_object);

    bool result = planning_scene_interface_.applyCollisionObjects(collision_objects);
    if(result)
    {
        RCLCPP_INFO(node_->get_logger(), "successfully add robot base collision");
    }
    else
    {
        RCLCPP_INFO(node_->get_logger(), "fail to add robot base collision");
    }
    return result;
}

bool RetailManipulator::add_releasebox_as_collision()
{
    moveit_msgs::msg::CollisionObject collision_object;
    collision_object.header.frame_id = move_group_->getPlanningFrame();
    collision_object.id = "release_box";

    shape_msgs::msg::SolidPrimitive primitive;
    primitive.type = primitive.BOX;
    primitive.dimensions.resize(3);
    primitive.dimensions[primitive.BOX_X] = release_box_width_;
    primitive.dimensions[primitive.BOX_Y] = release_box_length_;
    primitive.dimensions[primitive.BOX_Z] = release_box_height_ - 0.005;

    geometry_msgs::msg::Pose robot_base_pose;
    robot_base_pose.position.x= release_box_width_/2-robot_base_length_/2;
    robot_base_pose.position.y= 0;
    robot_base_pose.position.z = release_box_height_/2 + 0.005;
    robot_base_pose.orientation.x = 0;
    robot_base_pose.orientation.y = 0;
    robot_base_pose.orientation.z = 1;
    robot_base_pose.orientation.w = 0;

    collision_object.primitives.push_back(primitive);
    collision_object.primitive_poses.push_back(robot_base_pose);
    collision_object.operation = collision_object.ADD;

    std::vector<moveit_msgs::msg::CollisionObject> collision_objects;
    collision_objects.push_back(collision_object);

    bool result = planning_scene_interface_.applyCollisionObjects(collision_objects);
    if(result)
    {
        RCLCPP_INFO(node_->get_logger(), "successfully add release box collision");
    }
    else
    {
        RCLCPP_INFO(node_->get_logger(), "fail to add release box collision");
    }
    return result;
}

void RetailManipulator::add_cable_as_collision()
{
    geometry_msgs::msg::TransformStamped endEffectorTransformStamped;
    try{
        endEffectorTransformStamped = tf_buffer_.lookupTransform("arm_base_link", "Link00",
                                                rclcpp::Time(0), std::chrono::seconds(2));
    }
    catch (tf2::TransformException& ex){
        RCLCPP_ERROR(node_->get_logger(), "%s",ex.what());
    }
    geometry_msgs::msg::Pose arm_base_pose;
    arm_base_pose.position.x = 0.0;
    arm_base_pose.position.y = 0.0;
    arm_base_pose.position.z = 0.0;
    arm_base_pose.orientation.x = 0.0;
    arm_base_pose.orientation.y = 0.0;
    arm_base_pose.orientation.z = 0.0;
    arm_base_pose.orientation.w = 1.0;
    geometry_msgs::msg::Pose end_effector_pose;
    tf2::doTransform(arm_base_pose, end_effector_pose, endEffectorTransformStamped);
    RCLCPP_INFO(node_->get_logger(), "end_effector_pose position x is %f, y is %f, z is %f, orientation x is %f, y i %f, z is %f, w is %f", end_effector_pose.position.x,
            end_effector_pose.position.y, end_effector_pose.position.z, end_effector_pose.orientation.x, end_effector_pose.orientation.y, end_effector_pose.orientation.z, end_effector_pose.orientation.w);
    geometry_msgs::msg::Pose gripper_cable_pose = calnewpose_xyz(end_effector_pose, -0.03, 0.00, -0.055);
    gripper_cable.link_name = "Link00";
    /* The header must contain a valid TF frame*/
    gripper_cable.object.header.frame_id = move_group_->getPlanningFrame();
    /* set object id */
    gripper_cable.object.id = "gripper_cable";

    shape_msgs::msg::SolidPrimitive cable_primitive;
    cable_primitive.type = cable_primitive.BOX;
    cable_primitive.dimensions.resize(3);
    cable_primitive.dimensions[cable_primitive.BOX_X] = 0.06;
    cable_primitive.dimensions[cable_primitive.BOX_Y] = 0.08;
    cable_primitive.dimensions[cable_primitive.BOX_Z] = 0.028;

    gripper_cable.object.primitives.push_back(cable_primitive);
    gripper_cable.object.primitive_poses.push_back(gripper_cable_pose);
    gripper_cable.object.operation = gripper_cable.object.ADD;

    gripper_cable.touch_links = std::vector<std::string>{"Link00"};

    planning_scene_interface_.applyAttachedCollisionObject(gripper_cable);
    RCLCPP_INFO(node_->get_logger(), "successfully attach cable collision");
}

void RetailManipulator::add_target_object_as_collision(geometry_msgs::msg::Pose obj_pose)
{
    moveit_msgs::msg::CollisionObject collision_object;
    collision_object.header.frame_id = move_group_->getPlanningFrame();
    collision_object.id = "object";

    shape_msgs::msg::SolidPrimitive primitive;
    primitive.type = primitive.CYLINDER;
    primitive.dimensions.resize(2);
    /* Setting height of cylinder. */
    primitive.dimensions[0] = item_obstacle_height_;
    /* Setting radius of cylinder. */
    primitive.dimensions[1] = item_obstacle_radius_;

    collision_object.primitives.push_back(primitive);
    collision_object.primitive_poses.push_back(obj_pose);
    collision_object.operation = collision_object.ADD;

    std::vector<moveit_msgs::msg::CollisionObject> collision_objects;
    collision_objects.push_back(collision_object);

    planning_scene_interface_.addCollisionObjects(collision_objects);
    RCLCPP_INFO(node_->get_logger(), "successfully add collision object");
}

void RetailManipulator::attach_extension_to_gripper()
{
    geometry_msgs::msg::TransformStamped endEffectorTransformStamped;
    try{
        endEffectorTransformStamped = tf_buffer_.lookupTransform("arm_base_link", "Link00",
                                                rclcpp::Time(0), std::chrono::seconds(2));
    }
    catch (tf2::TransformException& ex){
        RCLCPP_ERROR(node_->get_logger(), "%s",ex.what());
    }
    geometry_msgs::msg::Pose arm_base_pose;
    arm_base_pose.position.x = 0.0;
    arm_base_pose.position.y = 0.0;
    arm_base_pose.position.z = 0.0;
    arm_base_pose.orientation.x = 0.0;
    arm_base_pose.orientation.y = 0.0;
    arm_base_pose.orientation.z = 0.0;
    arm_base_pose.orientation.w = 1.0;
    geometry_msgs::msg::Pose end_effector_pose;
    tf2::doTransform(arm_base_pose, end_effector_pose, endEffectorTransformStamped);
    RCLCPP_INFO(node_->get_logger(), "end_effector_pose position x is %f, y is %f, z is %f, orientation x is %f, y i %f, z is %f, w is %f", end_effector_pose.position.x,
            end_effector_pose.position.y, end_effector_pose.position.z, end_effector_pose.orientation.x, end_effector_pose.orientation.y, end_effector_pose.orientation.z, end_effector_pose.orientation.w);
    geometry_msgs::msg::Pose left_gripper_extension_pose = calnewpose_xyz(end_effector_pose, 0.145, 0.0425, -0.01);
    geometry_msgs::msg::Pose right_gripper_extension_pose = calnewpose_xyz(end_effector_pose, 0.145, -0.0425, -0.01);
    left_gripper_extension.link_name = "Link00";
    /* The header must contain a valid TF frame*/
    left_gripper_extension.object.header.frame_id = move_group_->getPlanningFrame();
    /* set object id */
    left_gripper_extension.object.id = "left_gripper_extension";

    right_gripper_extension.link_name = "Link00";
    /* The header must contain a valid TF frame*/
    right_gripper_extension.object.header.frame_id = move_group_->getPlanningFrame();
    /* set object id */
    right_gripper_extension.object.id = "right_gripper_extension";

    shape_msgs::msg::SolidPrimitive left_primitive;
    left_primitive.type = left_primitive.BOX;
    left_primitive.dimensions.resize(3);
    left_primitive.dimensions[left_primitive.BOX_X] = 0.075;
    left_primitive.dimensions[left_primitive.BOX_Y] = 0.002;
    left_primitive.dimensions[left_primitive.BOX_Z] = 0.02;

    shape_msgs::msg::SolidPrimitive right_primitive;
    right_primitive.type = right_primitive.BOX;
    right_primitive.dimensions.resize(3);
    right_primitive.dimensions[right_primitive.BOX_X] = 0.075;
    right_primitive.dimensions[right_primitive.BOX_Y] = 0.002;
    right_primitive.dimensions[right_primitive.BOX_Z] = 0.02;

    left_gripper_extension.object.primitives.push_back(left_primitive);
    left_gripper_extension.object.primitive_poses.push_back(left_gripper_extension_pose);
    left_gripper_extension.object.operation = left_gripper_extension.object.ADD;

    left_gripper_extension.touch_links = std::vector<std::string>{"Link00"};

    planning_scene_interface_.applyAttachedCollisionObject(left_gripper_extension);

    right_gripper_extension.object.primitives.push_back(right_primitive);
    right_gripper_extension.object.primitive_poses.push_back(right_gripper_extension_pose);
    right_gripper_extension.object.operation = right_gripper_extension.object.ADD;

    right_gripper_extension.touch_links = std::vector<std::string>{"Link00"};

    planning_scene_interface_.applyAttachedCollisionObject(right_gripper_extension);
}

moveit_msgs::msg::AttachedCollisionObject RetailManipulator::attach_object_to_baselink(geometry_msgs::msg::Pose obj_pose)
{
    moveit_msgs::msg::AttachedCollisionObject attached_object;
    attached_object.link_name = "arm_base_link";
    /* The header must contain a valid TF frame*/
    attached_object.object.header.frame_id = move_group_->getPlanningFrame();
    /* set object id */
    attached_object.object.id = "object";

    shape_msgs::msg::SolidPrimitive primitive;
    primitive.type = primitive.CYLINDER;
    primitive.dimensions.resize(2);
    /* Setting height of cylinder. */
    primitive.dimensions[0] = item_obstacle_height_;
    /* Setting radius of cylinder. */
    primitive.dimensions[1] = item_obstacle_radius_;

    attached_object.object.primitives.push_back(primitive);
    attached_object.object.primitive_poses.push_back(obj_pose);
    attached_object.object.operation = attached_object.object.ADD;

    attached_object.touch_links = std::vector<std::string>{"Link00"};

    planning_scene_interface_.applyAttachedCollisionObject(attached_object);
    RCLCPP_INFO(node_->get_logger(), "successfully attach object to arm base link");
    return attached_object;
}

moveit_msgs::msg::AttachedCollisionObject RetailManipulator::attach_object_to_gripper(geometry_msgs::msg::Pose bottle_pos)
{
    moveit_msgs::msg::AttachedCollisionObject attached_object;
    attached_object.link_name = "Link00";
    /* The header must contain a valid TF frame*/
    attached_object.object.header.frame_id = move_group_->getPlanningFrame();
    /* set object id */
    attached_object.object.id = "object";

    shape_msgs::msg::SolidPrimitive primitive;
    primitive.type = primitive.CYLINDER;
    primitive.dimensions.resize(2);
    /* Setting height of cylinder. */
    primitive.dimensions[0] = item_obstacle_height_;
    /* Setting radius of cylinder. */
    primitive.dimensions[1] = item_obstacle_radius_;

    attached_object.object.primitives.push_back(primitive);
    attached_object.object.primitive_poses.push_back(bottle_pos);
    attached_object.object.operation = attached_object.object.ADD;

    attached_object.touch_links = std::vector<std::string>{"Link00"};

    planning_scene_interface_.applyAttachedCollisionObject(attached_object);
    RCLCPP_INFO(node_->get_logger(), "successfully attach object to gripper");
    return attached_object;
}

void RetailManipulator::remove_attached_object(moveit_msgs::msg::AttachedCollisionObject attached_object)
{
    std::vector<std::string> obj_ids;
    obj_ids.push_back(attached_object.object.id);
    moveit_msgs::msg::AttachedCollisionObject detach_object;
    detach_object.link_name = attached_object.link_name;
    /* The header must contain a valid TF frame*/
    detach_object.object.header.frame_id = move_group_->getPlanningFrame();
    /* The id of the object */
    detach_object.object.id = attached_object.object.id;
    detach_object.object.operation = attached_object.object.REMOVE;
    planning_scene_interface_.applyAttachedCollisionObject(detach_object);
    planning_scene_interface_.removeCollisionObjects(obj_ids);
    RCLCPP_INFO(node_->get_logger(), "successfully remove attached object");
}

void RetailManipulator::remove_target_collision_object()
{
    std::vector<std::string> obj_ids;
    obj_ids.push_back("object");
    planning_scene_interface_.removeCollisionObjects(obj_ids);
    RCLCPP_INFO(node_->get_logger(), "successfully remove collision object");
}

void RetailManipulator::connect_gripper()
{
    gripper_client = socket(AF_INET, SOCK_STREAM, 0);
    if (gripper_client == -1) {
        perror("Socket creation failed");
        return;
    }
    struct sockaddr_in server_addr;
    server_addr.sin_family = AF_INET;
    server_addr.sin_port = htons(8080);
    server_addr.sin_addr.s_addr = inet_addr("192.168.1.18");
    RCLCPP_INFO(node_->get_logger(), "connection inited");
    if (connect(gripper_client, (struct sockaddr *)&server_addr, sizeof(server_addr)) < 0) {
        perror("Connection failed");
        return;
    }

    RCLCPP_INFO(node_->get_logger(), "connected");
    // 设置set_modbus_mode
    std::string set_modbus_mode = "{\"command\":\"set_modbus_mode\",\"port\":1,\"baudrate\":9600,\"timeout\":5}\r\n";
    // 读取多个寄存器：
    std::string read_jicunqi = "{\"command\":\"write_single_register\",\"port\":1,\"address\":45,\"data\":0,\"device\":1}\r\n";
    // 设置24伏输出
    std::string set_24 = "{\"command\":\"set_tool_voltage\",\"voltage_type\":3}\r\n";
    // 设置速度
    std::string speed = "{\"command\":\"write_registers\",\"port\":1,\"address\":38,\"num\":2,\"data\":[12, 8, 0, 0],\"device\":1}\r\n";

    send(gripper_client, set_modbus_mode.c_str(), set_modbus_mode.size(), 0);
    char buffer[1024] = {0};
    recv(gripper_client, buffer, 1024, 0);
    std::string response_set_modbus_mode(buffer);

    send(gripper_client, set_24.c_str(), set_24.size(), 0);
    recv(gripper_client, buffer, 1024, 0);
    std::string response_set_24(buffer);

    send(gripper_client, read_jicunqi.c_str(), read_jicunqi.size(), 0);
    recv(gripper_client, buffer, 1024, 0);
    std::string response_read_jicunqi(buffer);

    send(gripper_client, speed.c_str(), speed.size(), 0);
    recv(gripper_client, buffer, 1024, 0);
    std::string response_speed(buffer);
    // 打印所有的响应
    std::cout << "Response set_modbus_mode: " << response_set_modbus_mode << std::endl;
    std::cout << "Response set_24: " << response_set_24 << std::endl;
    std::cout << "Response read_jicunqi: " << response_read_jicunqi << std::endl;
    std::cout << "Response speed: " << response_speed << std::endl;
}

void RetailManipulator::disconnect_gripper()
{
    close(gripper_client);
}

void RetailManipulator::gripper_close()
{
    if(gripper_type == gripperType::SOFTGRIPPER)
    {
        std::string close = "{\"command\":\"write_registers\",\"port\":1,\"address\":43,\"num\":2,\"data\":[0, 5, 26, -128],\"device\":1}\r\n";
        char buffer[1024] = {0};
        send(gripper_client, close.c_str(), close.size(), 0);
        recv(gripper_client, buffer, 1024, 0);
        std::string response_close(buffer);
        std::cout << "Response close: " << response_close << std::endl;
    }
    else if(gripper_type == gripperType::HARDGRIPPER)
    {
        rm_ros_interfaces::msg::Gripperpick pickWay;
        pickWay.force = 750;
        pickWay.speed = 1000;
        pick_pub_->publish(pickWay);
    }
    RCLCPP_INFO(node_->get_logger(),"********Gripper Start to Close***********");
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    holding_ = true;  // robot holds object
}

void RetailManipulator::gripper_open()
{
    if(gripper_type == gripperType::SOFTGRIPPER)
    {
        std::string open = "{\"command\":\"write_registers\",\"port\":1,\"address\":43,\"num\":2,\"data\":[0, 1, -122, -96],\"device\":1}\r\n";
        char buffer[1024] = {0};
        send(gripper_client, open.c_str(), open.size(), 0);
        recv(gripper_client, buffer, 1024, 0);
        std::string response_open(buffer);
        holding_ = false;  // robot release object
        std::cout << "Response open: " << response_open << std::endl;
    }
    else if(gripper_type == gripperType::HARDGRIPPER)
    {
        rm_ros_interfaces::msg::Gripperset openWay;
        openWay.position = 1000;
        set_pub_->publish(openWay);
    }
    RCLCPP_INFO(node_->get_logger(),"********Gripper Start to Open***********");
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    holding_ = false;  // robot release object
}

void RetailManipulator::foced_go_back()
{
    // RCLCPP_INFO(node_->get_logger(), "because of grasp failure, foced go back 10cm!!!");
    // geometry_msgs::msg::Pose goalPos = calnewpose_xyz(goal_objects_[0].GoalPos, x1_, y1_, z1_);
    // // auto res = gotoDestinationAsyncCartesianPath(goal_objects_[0].GoalPos, goalPos, "foced go back", false);
    // // auto res = gotoDestinationAsyncMove(goalPos, "foced go back");
    // if(res == trajectory::TIMED_OUT)
    // {
    //     detailed_info = detailInfo::MOVEIT_TIMED_OUT;
    //     RCLCPP_INFO(node_->get_logger(), "Fail to go back 10cm!!!");
    //     goalPos = calnewpose_xyz(goal_objects_[0].GoalPos, x1_, y1_, z3_);
    //     // auto res = gotoDestinationAsyncCartesianPath(goal_objects_[0].GoalPos, goalPos, "foced go back 2", false);
    //     // robot_state = state::GRASP_FAIL;
    //     // if(obstacle_avoidance_)
    //     // {
    //     //     remove_target_collision_object();
    //     //     // remove_attached_object(left_gripper_extension);
    //     //     // remove_attached_object(right_gripper_extension);
    //     // }
    //     // do sth to try again, maybe change some angle
    // }
    // else if(res == trajectory::MOVE_SUCCESS)
    // {
    //     RCLCPP_INFO(node_->get_logger(), "Successfully foced go back 10cm!!!");
    // }
    // else
    // {
    //     detailed_info = detailInfo::MOVEIT_EXECUTE_FAIL;
    //     // robot_state = state::GRASP_FAIL;
    //     RCLCPP_INFO(node_->get_logger(), "Fail to go back 10cm!!!");
    //     goalPos = calnewpose_xyz(goal_objects_[0].GoalPos, x1_, y1_, z3_);
    //     // auto res = gotoDestinationAsyncCartesianPath(goal_objects_[0].GoalPos, goalPos, "foced go back 2", false);
    // }
}

void RetailManipulator::get_rid_of_obstacle(int release_fail_times)
{
    RCLCPP_INFO(node_->get_logger(), "!!!!!! because of unexpected obstacle, need to get rid of it !!!!!!!");
    auto request = std::make_shared<std_srvs::srv::Empty::Request>();
    octomap_client_->async_send_request(request);
    RCLCPP_INFO(node_->get_logger(), "Clear Octomap!");
    std::this_thread::sleep_for(std::chrono::milliseconds(1200));
    robot_state = state::RELEASE;
    if(release_fail_times == max_release_times_)
    {
        auto current_pose = move_group_->getCurrentPose();
        auto begin_pose = transformToEndEffPose(current_pose.pose);
        auto goalPos = calnewpose_xyz(begin_pose, -0.14, 0.0, 0.07);
        RCLCPP_INFO(node_->get_logger(), "goalPos position x is %f, y is %f, z is %f, orientation x is %f, y is %f, z is %f, w is %f", goalPos.position.x,
            goalPos.position.y, goalPos.position.z, goalPos.orientation.x, goalPos.orientation.y, goalPos.orientation.z, goalPos.orientation.w);
        auto res = gotoDestinationAsyncCartesianPath(begin_pose, goalPos, "get rid of obstacles", false, 0.8);
        if(res == trajectory::TIMED_OUT)
        {
            // do sth to try again, maybe change some angle
            detailed_info = detailInfo::MOVEIT_TIMED_OUT;
            robot_state = state::RELEASE_FAIL;
        }
        else if(res == trajectory::MOVE_SUCCESS)
        {
            detailed_info = detailInfo::MISSION_SUCCESS;
            robot_state = state::RELEASE;
        }
        else
        {
            detailed_info = detailInfo::MOVEIT_EXECUTE_FAIL;
            robot_state = state::RELEASE_FAIL;
        }
    }
}

void RetailManipulator::standby()
{
    RCLCPP_INFO(node_->get_logger(), "############ STANDBY START #############");
    move_group_->setJointValueTarget(standby_joints);
    move_group_->move();
    if(grasp_num_ > 0)
    {
        RCLCPP_INFO(node_->get_logger(), "############ Ready for next GRASP #############");
        if(scan_times == "once")
        {
            robot_state = state::GRASP;
        }
        else if(scan_times == "multi")
        {
            robot_state = state::SCAN;
        }
    }
}

void RetailManipulator::face_to_object(double theta)
{
    RCLCPP_INFO(node_->get_logger(), "############ FACE TO OBJECT #############");
    // move_group_->setMaxVelocityScalingFactor(1);
    // std::vector<double> goal_joints = {theta, 1.30739, -1.31353, -0.0726444, -1.94049, -3.1637}; // wos demo
    std::vector<double> goal_joints;
    if(object_floor == floor::FIRST_FLOOR)
    {
        // goal_joints = {theta, 1.7818718318939208, -1.92168125, 0.024238051015138627, -1.7413355159759523, -0.0005758499968796969};
        goal_joints = scan_first_floor_joints;
        goal_joints[0] = theta;
    }
    else if (object_floor == floor::SECOND_FLOOR)
    {
        // goal_joints = {theta, 1.4371994510650634, -1.5770088691711426, 0.0271521999001503, -1.74969400100708, -0.0004013500007800758}; 
        goal_joints = scan_second_floor_joints;
        goal_joints[0] = theta;
    }
    move_group_->setJointValueTarget(goal_joints);
    auto res = move_group_->move();
    if(res == moveit::core::MoveItErrorCode::TIMED_OUT)
    {
        detailed_info = detailInfo::MOVEIT_TIMED_OUT;
        robot_state = state::SCAN;
        // do sth to try again, maybe change some angle
        RCLCPP_INFO(node_->get_logger(), "Fail to let arm face to object");
        return;
    }
    else if(res == moveit::core::MoveItErrorCode::SUCCESS)
    {
        RCLCPP_INFO(node_->get_logger(), "Successfully face to object");
    }
    else
    {
        detailed_info = detailInfo::MOVEIT_EXECUTE_FAIL;
        robot_state = state::SCAN;
        RCLCPP_INFO(node_->get_logger(), "Fail to let arm face to object");
        return;
    }
    // std::this_thread::sleep_for(std::chrono::milliseconds(50));
    auto wake_msg = std::make_shared<std_msgs::msg::Bool>();
    wake_msg->data = true;
    yolo_wake_pub_->publish(*wake_msg);
    RCLCPP_INFO(node_->get_logger(), "publish to wake up yolo!");
    pose_estimator_->startPoseEstimation();
    update_start();
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    RCLCPP_INFO(node_->get_logger(), "############ FACE TO OBJECT END #############");
}

void RetailManipulator::repeat_scan(double theta)
{
    RCLCPP_INFO(node_->get_logger(), "############ REPEAT SCAN #############");
    auto joints = move_group_->getCurrentJointValues();
    joints[0] = theta + actual_scan_theta_;
    move_group_->setJointValueTarget(joints);
    // move_group_->asyncMove();
    move_group_->move();
    // waitForCompletionOrStop();
    joints[0] = theta - actual_scan_theta_;
    move_group_->setJointValueTarget(joints);
    // move_group_->asyncMove();
    move_group_->move();
    // waitForCompletionOrStop();
    RCLCPP_INFO(node_->get_logger(), "############ REPEAT SCAN END #############");
}

void RetailManipulator::left_right_scan(double theta)
{
    RCLCPP_INFO(node_->get_logger(), "############ LEFT RIGHT SCAN #############");
    auto joints = move_group_->getCurrentJointValues();
    joints[0] = theta + left_right_theta_;
    if(joints[0] > 3.1)
        joints[0] = 3.1;
    RCLCPP_INFO(node_->get_logger(), "left theta is %f", joints[0]);
    move_group_->setJointValueTarget(joints);
    // move_group_->asyncMove();
    move_group_->move();
    // waitForCompletionOrStop();
    joints[0] = theta - left_right_theta_;
    if(joints[0] < -3.1)
        joints[0] = -3.1;
    RCLCPP_INFO(node_->get_logger(), "right theta is %f", joints[0]);
    move_group_->setJointValueTarget(joints);
    // move_group_->asyncMove();
    move_group_->move();
    // waitForCompletionOrStop();
    RCLCPP_INFO(node_->get_logger(), "############ LEFT RIGHT SCAN END #############");
    move_group_->setMaxVelocityScalingFactor(other_speed_);
}

void RetailManipulator::up_down_scan(double theta)
{
    RCLCPP_INFO(node_->get_logger(), "############ UP DOWN SCAN #############");
    move_group_->setMaxVelocityScalingFactor(scan_obstacle_speed_);
    // move_group_->setMaxVelocityScalingFactor(1);
    // std::vector<double> goal_joints = {theta, 1.30739, -1.31353, -0.0726444, -1.94049, -3.1637}; // wos demo
    std::vector<double> goal_joints;
    if(object_floor == floor::FIRST_FLOOR)
    {
        // goal_joints = {theta, 1.7818718318939208, -1.92168125, 0.024238051015138627, -1.7413355159759523, -0.0005758499968796969};
        goal_joints = scan_first_floor_joints;
        goal_joints[0] = theta;
    }
    else if (object_floor == floor::SECOND_FLOOR)
    {
        // goal_joints = {theta, 1.4371994510650634, -1.5770088691711426, 0.0271521999001503, -1.74969400100708, -0.0004013500007800758}; 
        goal_joints = scan_second_floor_joints;
        goal_joints[0] = theta;
    }
    move_group_->setJointValueTarget(goal_joints);
    auto res = move_group_->move();
    if(res == moveit::core::MoveItErrorCode::TIMED_OUT)
    {
        detailed_info = detailInfo::MOVEIT_TIMED_OUT;
        // robot_state = state::SCAN;
        // do sth to try again, maybe change some angle
        RCLCPP_INFO(node_->get_logger(), "Fail to let arm up and down");
        return;
    }
    else if(res == moveit::core::MoveItErrorCode::SUCCESS)
    {
        RCLCPP_INFO(node_->get_logger(), "Successfully let arm up and down");
    }
    else
    {
        detailed_info = detailInfo::MOVEIT_EXECUTE_FAIL;
        // robot_state = state::SCAN;
        RCLCPP_INFO(node_->get_logger(), "Fail to let arm up and down");
        return;
    }
    goal_joints[2] += up_down_theta_;
    move_group_->setJointValueTarget(goal_joints);
    res = move_group_->move();
    if(res == moveit::core::MoveItErrorCode::TIMED_OUT)
    {
        detailed_info = detailInfo::MOVEIT_TIMED_OUT;
        // robot_state = state::SCAN;
        // do sth to try again, maybe change some angle
        RCLCPP_INFO(node_->get_logger(), "Fail to let arm up and down");
        return;
    }
    else if(res == moveit::core::MoveItErrorCode::SUCCESS)
    {
        RCLCPP_INFO(node_->get_logger(), "Successfully let arm up and down");
    }
    else
    {
        detailed_info = detailInfo::MOVEIT_EXECUTE_FAIL;
        // robot_state = state::SCAN;
        RCLCPP_INFO(node_->get_logger(), "Fail to let arm up and down");
        return;
    }
    // goal_joints[2] -= up_down_theta_;
    // move_group_->setJointValueTarget(goal_joints);
    // res = move_group_->move();
    // if(res == moveit::core::MoveItErrorCode::TIMED_OUT)
    // {
    //     detailed_info = detailInfo::MOVEIT_TIMED_OUT;
    //     // robot_state = state::SCAN;
    //     // do sth to try again, maybe change some angle
    //     RCLCPP_INFO(node_->get_logger(), "Fail to let arm up and down");
    //     return;
    // }
    // else if(res == moveit::core::MoveItErrorCode::SUCCESS)
    // {
    //     RCLCPP_INFO(node_->get_logger(), "Successfully let arm up and down");
    // }
    // else
    // {
    //     detailed_info = detailInfo::MOVEIT_EXECUTE_FAIL;
    //     // robot_state = state::SCAN;
    //     RCLCPP_INFO(node_->get_logger(), "Fail to let arm up and down");
    //     return;
    // }
    RCLCPP_INFO(node_->get_logger(), "############ UP DOWN SCAN END #############");
}

void RetailManipulator::scan(int count)
{
    RCLCPP_INFO(node_->get_logger(), "############ SCAN START #############");
    double theta = atan2(-object_pose_.position.y, -object_pose_.position.x);
    RCLCPP_INFO(node_->get_logger(), "theta is %f", theta);
    if(count == 0)
    {
        up_down_scan(theta);
        left_right_scan(theta);
        face_to_object(theta);
        // std::this_thread::sleep_for(std::chrono::milliseconds(100000));
    }
    if(object_state == seen::NOT_SEEN)
    {
        repeat_scan(theta);
    }
    RCLCPP_INFO(node_->get_logger(), "############ SCAN END #############");
}

void RetailManipulator::grasp()
{
    RCLCPP_INFO(node_->get_logger(), "############ GRASP START #############");
    geometry_msgs::msg::Pose goalPos;
    if(obstacle_avoidance_)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(1200));
        add_target_object_as_collision(goal_objects_[0].GoalPos);
    }
    auto distance = euclideanDistancexyz(goal_objects_[0].GoalPos);
    RCLCPP_INFO(node_->get_logger(), "****** current grasping distance is %f *******", distance);
    goalPos = calnewpose_xyz(goal_objects_[0].GoalPos, x1_, y1_, z1_);
    auto res = gotoDestinationAsyncMove(goalPos, "1st grasp");
    if(res == trajectory::TIMED_OUT)
    {
        detailed_info = detailInfo::MOVEIT_TIMED_OUT;
        robot_state = state::GRASP_FAIL;
        if(obstacle_avoidance_)
        {
            remove_target_collision_object();
        }
        // do sth to try again, maybe change some angle
    }
    else if(res == trajectory::MOVE_SUCCESS)
    {
        moveit_msgs::msg::AttachedCollisionObject attach_obj;
        if(obstacle_avoidance_)
        {
            remove_target_collision_object();
            attach_obj = attach_object_to_baselink(goal_objects_[0].GoalPos);
        }
        // if(goal_objects_[0].shape.type == rv_gpe::Type::BOTTLE)
        //     x2_++;
        if(cartesianPathPlanRes(goalPos))
        {
            geometry_msgs::msg::Pose goalPos2;
            if(goal_objects_[0].shape.type == rv_gpe::Type::BOTTLE)
            {
                goalPos2 = calnewpose_xyz(goalPos, x2_+0.01, y2_, z2_);
            }
            else
            {
                goalPos2 = calnewpose_xyz(goalPos, x2_, y2_, z2_);
            }
            RCLCPP_INFO(node_->get_logger(), "goalPos2 position x is %f, y is %f, z is %f, orientation x is %f, y is %f, z is %f, w is %f", goalPos2.position.x,
                    goalPos2.position.y, goalPos2.position.z, goalPos2.orientation.x, goalPos2.orientation.y, goalPos2.orientation.z, goalPos2.orientation.w);
            res = gotoDestinationAsyncCartesianPath(goalPos, goalPos2, "2nd grasp", false, 1.0);
            if(res == trajectory::TIMED_OUT)
            {
                // do sth to try again, maybe change some angle
                detailed_info = detailInfo::MOVEIT_TIMED_OUT;
                robot_state = state::GRASP_FAIL;
                if(obstacle_avoidance_)
                {
                    remove_attached_object(attach_obj);
                }
            }
            else if(res == trajectory::MOVE_SUCCESS)
            {
                if(obstacle_avoidance_)
                {
                    remove_attached_object(attach_obj);
                }
                gripper_close();
                if(obstacle_avoidance_)
                {
                    attach_object = attach_object_to_gripper(goal_objects_[0].GoalPos);
                }
                auto current_pose = move_group_->getCurrentPose();
                auto begin_pose = transformToEndEffPose(current_pose.pose);
                auto goalPos3 = calnewpose_xyz(begin_pose, x3_, y3_, z3_);
                RCLCPP_INFO(node_->get_logger(), "goalPos3 position x is %f, y is %f, z is %f, orientation x is %f, y is %f, z is %f, w is %f", goalPos3.position.x,
                    goalPos3.position.y, goalPos3.position.z, goalPos3.orientation.x, goalPos3.orientation.y, goalPos3.orientation.z, goalPos3.orientation.w);
                res = gotoDestinationAsyncCartesianPath(begin_pose, goalPos3, "3rd grasp", false, 0.8);
                if(res == trajectory::TIMED_OUT)
                {
                    // do sth to try again, maybe change some angle
                    detailed_info = detailInfo::MOVEIT_TIMED_OUT;
                    robot_state = state::GRASP_FAIL;
                }
                else if(res == trajectory::MOVE_SUCCESS)
                {
                    current_pose = move_group_->getCurrentPose();
                    begin_pose = transformToEndEffPose(current_pose.pose);
                    auto goalPos4 = calnewpose_xyz(begin_pose, x4_, y4_, z4_);
                    RCLCPP_INFO(node_->get_logger(), "goalPos4 position x is %f, y is %f, z is %f, orientation x is %f, y is %f, z is %f, w is %f", goalPos4.position.x,
                    goalPos4.position.y, goalPos4.position.z, goalPos4.orientation.x, goalPos4.orientation.y, goalPos4.orientation.z, goalPos4.orientation.w);
                    res = gotoDestinationAsyncCartesianPath(begin_pose, goalPos4, "4st grasp", false, 0.6);
                    if(res == trajectory::TIMED_OUT)
                    {
                        // do sth to try again, maybe change some angle
                        detailed_info = detailInfo::MOVEIT_TIMED_OUT;
                        robot_state = state::GRASP_FAIL;
                    }
                    else if(res == trajectory::MOVE_SUCCESS)
                    {
                        RCLCPP_INFO(node_->get_logger(), "Successfully grasped %s", object_type_.c_str());
                        robot_state = state::RELEASE;
                    }
                    else
                    {
                        detailed_info = detailInfo::MOVEIT_EXECUTE_FAIL;
                        robot_state = state::GRASP_FAIL;
                    }
                }
                else
                {
                    detailed_info = detailInfo::MOVEIT_EXECUTE_FAIL;
                    robot_state = state::GRASP_FAIL;
                }
            }
            else
            {
                detailed_info = detailInfo::MOVEIT_EXECUTE_FAIL;
                robot_state = state::GRASP_FAIL;
                if(obstacle_avoidance_)
                {
                    remove_attached_object(attach_obj);
                }
            }
        }
        else
        {
            detailed_info = detailInfo::OUT_OF_REACH;
            robot_state = state::GRASP_FAIL;
            if(obstacle_avoidance_)
            {
                remove_attached_object(attach_obj);
            }
        }        
    }
    else
    {
        detailed_info = detailInfo::MOVEIT_EXECUTE_FAIL;
        robot_state = state::GRASP_FAIL;
        if(obstacle_avoidance_)
        {
            remove_target_collision_object();
            // remove_attached_object(left_gripper_extension);
            // remove_attached_object(right_gripper_extension);
        }
    }
    RCLCPP_INFO(node_->get_logger(), "############ GRASP END #############");
}

void RetailManipulator::release()
{
    RCLCPP_INFO(node_->get_logger(), "############ RELEASE START #############");
    // if(obstacle_avoidance_)
    // {
    //     attach_extension_to_gripper();
    // }
    move_group_->setJointValueTarget(release_joints);
    auto res = move_group_->move();
    if(res == moveit::core::MoveItErrorCode::TIMED_OUT)
    {
        detailed_info = detailInfo::MOVEIT_TIMED_OUT;
        robot_state = state::RELEASE_FAIL;
        // do sth to try again, maybe change some angle
        // if(obstacle_avoidance_)
        // {
        //     remove_attached_object(attach_object); 
        // }
    }
    else if(res == moveit::core::MoveItErrorCode::SUCCESS)
    {
        RCLCPP_INFO(node_->get_logger(), "Successfully grasp %s, and release it", object_type_.c_str());
        gripper_open();
        robot_state = state::STANDBY;
        if(scan_times == "once")
        {
            grasp_num_--;
        }
        if(scan_times == "multi")
        {
            obj_num_--;
            grasp_num_ = obj_num_;
        }
        grasped_num_++;
        if(obstacle_avoidance_)
        {
            remove_attached_object(attach_object); 
        }
        if (!goal_objects_.empty()) 
        {
            goal_objects_.erase(goal_objects_.begin());
        }
        
    }
    else
    {
        detailed_info = detailInfo::MOVEIT_EXECUTE_FAIL;
        robot_state = state::RELEASE_FAIL;
        // if(obstacle_avoidance_)
        // {
        //     remove_attached_object(attach_object); 
        // }
    }
    RCLCPP_INFO(node_->get_logger(), "############ RELEASE END #############");
}

void RetailManipulator::release(int & fail_times)
{
    RCLCPP_INFO(node_->get_logger(), "############ RELEASE START #############");
    // if(obstacle_avoidance_)
    // {
    //     attach_extension_to_gripper();
    // }
    move_group_->setJointValueTarget(release_joints);
    auto res = move_group_->move();
    if(res == moveit::core::MoveItErrorCode::TIMED_OUT)
    {
        detailed_info = detailInfo::MOVEIT_TIMED_OUT;
        robot_state = state::RELEASE_FAIL;
        // do sth to try again, maybe change some angle
        // if(obstacle_avoidance_)
        // {
        //     remove_attached_object(attach_object); 
        // }
    }
    else if(res == moveit::core::MoveItErrorCode::SUCCESS)
    {
        RCLCPP_INFO(node_->get_logger(), "Successfully grasp %s, and release it", object_type_.c_str());
        gripper_open();
        robot_state = state::STANDBY;
        if(scan_times == "once")
        {
            grasp_num_--;
        }
        if(scan_times == "multi")
        {
            obj_num_--;
            grasp_num_ = obj_num_;
        }
        grasped_num_++;
        if(obstacle_avoidance_)
        {
            remove_attached_object(attach_object); 
        }
        if (!goal_objects_.empty()) 
        {
            goal_objects_.erase(goal_objects_.begin());
        }
        fail_times = 0;
    }
    else
    {
        detailed_info = detailInfo::MOVEIT_EXECUTE_FAIL;
        robot_state = state::RELEASE_FAIL;
        // if(obstacle_avoidance_)
        // {
        //     remove_attached_object(attach_object); 
        // }
    }
    RCLCPP_INFO(node_->get_logger(), "############ RELEASE END #############");
}

void RetailManipulator::pointCloudTransfer(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
    if(robot_state == state::SCAN && enable_transform_)
    {
        pointcloud_pub_->publish(*msg);
        RCLCPP_INFO(node_->get_logger(), "Transfer pointCloud");
    }
}

// pcl::PointCloud<pcl::PointXYZ>::Ptr RetailManipulator::convertToPCL(const rv::PointCloudType<float>& rv_cloud)
// {
//     pcl::PointCloud<pcl::PointXYZ>::Ptr pcl_cloud(new pcl::PointCloud<pcl::PointXYZ>);
//     for (const auto& point : rv_cloud) {
//         pcl::PointXYZ pcl_point;
//         pcl_point.x = point[0];
//         pcl_point.y = point[1];
//         pcl_point.z = point[2];
//         pcl_cloud->points.push_back(pcl_point);
//     }
//     pcl_cloud->width = pcl_cloud->points.size();
//     pcl_cloud->height = 1;
//     pcl_cloud->is_dense = true;
//     return pcl_cloud;
// }

// rv::PointCloudType<float> RetailManipulator::convertFromPCL(const pcl::PointCloud<pcl::PointXYZ>::Ptr& pcl_cloud)
// {
//     rv::PointCloudType<float> custom_cloud;
//     for (const auto& pcl_point : pcl_cloud->points) {
//         std::array<float, 3> point = {pcl_point.x, pcl_point.y, pcl_point.z};
//         custom_cloud.push_back(point);
//     }
//     return custom_cloud;
// }

// void RetailManipulator::pointCloudFilter(const sensor_msgs::msg::Image::SharedPtr depth_img)
// {
//     cv_bridge::CvImagePtr depth_ptr = cv_bridge::toCvCopy(depth_img, enc::TYPE_16UC1);
//     cv::Mat depth = depth_ptr->image.clone();
//     // rv::PointCloudType<float> cloud = point_cloud_processing->filtPointCloud(depth, 10);
//     // pcl::PointCloud<pcl::PointXYZ>::Ptr filtered_cloud = convertToPCL(cloud);
//     pcl::PointCloud<pcl::PointXYZ>::Ptr filtered_cloud;

//     sensor_msgs::msg::PointCloud2::SharedPtr output_msg(new sensor_msgs::msg::PointCloud2);
//     pcl::toROSMsg(*filtered_cloud, *output_msg);
//     output_msg->header = depth_img->header; // Maintain header information
    
//     pointcloud_pub_->publish(*output_msg);
// }
>>>>>>> CHANGE (faa6a2 robotic-service: Fix moveit version problem for object manip)
=======
// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "object_manipulation_service/robot_algorithms.hpp"
#include <iostream>
#include <ament_index_cpp/get_package_share_directory.hpp>
// using RvAction = manipulator_interfaces::action::Manipulator;
// using GoalHandleAction = rclcpp_action::ServerGoalHandle<RvAction>;
using namespace rm;
namespace enc = sensor_msgs::image_encodings;
RetailManipulator::RetailManipulator(const std::shared_ptr<rclcpp::Node>& node) : node_(node), traj_flag_(false), detailed_info(detailInfo::INITIAL), object_floor(floor::INVALID_FLOOR),
    mission_state(missionState::NO_MISSION), object_state(seen::NOT_SEEN), holding_(false), grasp_num_(-1), grasped_num_(0), obstacle_avoidance_(false), tf_buffer_(node_->get_clock())
{
    std::string package_share_directory = ament_index_cpp::get_package_share_directory("object_manipulation_service");
    std::string joints_file_path = package_share_directory + "/config/joints.yaml";
    std::string params_file_path = package_share_directory + "/config/params.yaml";
    std::cout << joints_file_path << std::endl;
    pose_estimator_ = std::make_shared<PoseEstimator>(node_);
    readParamFromYaml(params_file_path);
    readJointsFromYaml(joints_file_path);
   
    // std::cout << x2_ << std::endl;
    // point_cloud_processing = rv_pcp::CreatePointCloudProcessing();
    traj_result_sub_ = node_->create_subscription<moveit_msgs::action::ExecuteTrajectory_Result>(
            "/execute_trajectory/result", 10, std::bind(&RetailManipulator::trajResultCallback, this, std::placeholders::_1));
    camera_info_sub_ = node_->create_subscription<sensor_msgs::msg::CameraInfo>(
        "/arm_camera/color/camera_info", 10, std::bind(&RetailManipulator::cameraInfoCallback, this, std::placeholders::_1));
    // depth_sub_ = node_->create_subscription<sensor_msgs::msg::Image>(
    //     "/arm_camera/depth/image_raw", 10, std::bind(&RetailManipulator::pointCloudFilter, this, std::placeholders::_1));
    // if(enable_transform_)
    // {
        // Create publisher for point cloud
    pointcloud_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>(transform_topic_name_, 10);
    pointcloud_sub_ = node_->create_subscription<sensor_msgs::msg::PointCloud2>(
        "/arm_camera/depth/points", 10, std::bind(&RetailManipulator::pointCloudTransfer, this, std::placeholders::_1));
    // }

    set_pub_ = node_->create_publisher<rm_ros_interfaces::msg::Gripperset>("rm_driver/set_gripper_position_cmd", 10);
    pick_pub_ = node_->create_publisher<rm_ros_interfaces::msg::Gripperpick>("rm_driver/set_gripper_pick_cmd", 10);
    movel_pub_ = node_->create_publisher<rm_ros_interfaces::msg::Movel>("rm_driver/movel_cmd", 10);
    yolo_wake_pub_ = node_->create_publisher<std_msgs::msg::Bool>("/yolo/wake_flag", rclcpp::QoS(rclcpp::QoSInitialization::from_rmw(wake_qos), wake_qos));
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(tf_buffer_);
    
    octomap_client_ = node_->create_client<std_srvs::srv::Empty>("/clear_octomap");
    
    static const std::string PLANNING_GROUP = "arm";
    move_group_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(node_, PLANNING_GROUP);
    move_group_->allowReplanning(true);
    robot_model_loader_ = std::make_shared<robot_model_loader::RobotModelLoader>(node_, "robot_description");
    kinematic_model_ = robot_model_loader_->getModel();
    kinematic_state_ = std::make_shared<moveit::core::RobotState>(kinematic_model_);
    kinematic_state_->setToDefaultValues();
    std::string end_effector_link = move_group_->getEndEffectorLink();
    RCLCPP_INFO(node_->get_logger(), "end_effector_link is %s", end_effector_link.c_str());
    // wait for move group to init
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    auto request = std::make_shared<std_srvs::srv::Empty::Request>();
    octomap_client_->async_send_request(request);
    RCLCPP_INFO(node_->get_logger(), "Clear Octomap!");
    if(gripper_type == gripperType::SOFTGRIPPER)
    {
        connect_gripper();
    }
    else if(gripper_type == gripperType::HARDGRIPPER)
    {
        if(obstacle_avoidance_)
        {
            attach_extension_to_gripper();
        }
    }
    bool result = false;
    while(!result)
    {
        result = add_robotBase_as_collision();
    }
    result = false;
    while(!result)
    {
        result = add_releasebox_as_collision();
    }
    result = false;
    while(!result)
    {
        result = add_groud_as_collision();
    }
    // add_robotBase_as_collision();
    // add_releasebox_as_collision();
    // add_cable_as_collision();
    // add_groud_as_collision();
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    standby();
    gripper_open();
    RCLCPP_INFO(node_->get_logger(), "RetailManipulator inited");
}

RetailManipulator::~RetailManipulator()
{
    if(gripper_type == gripperType::SOFTGRIPPER)
    {
        disconnect_gripper();
    }
    else if(gripper_type == gripperType::HARDGRIPPER)
    {
        remove_attached_object(left_gripper_extension);
        remove_attached_object(right_gripper_extension);
    }
    standby();
    // update_thread kill
}

void RetailManipulator::cameraInfoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr msg) 
{
    rvCameraIntrinsic depthIntrinsic;
    depthIntrinsic.principalPoint[0] = msg->k[2];
    depthIntrinsic.principalPoint[1] = msg->k[5];
    depthIntrinsic.focalLength[0] = msg->k[0];
    depthIntrinsic.focalLength[1] = msg->k[4];
    // point_cloud_processing->setIntrinsic(&depthIntrinsic);
    RCLCPP_INFO(node_->get_logger(), "px is %f, py is %f, cx is %f, cy is %f", depthIntrinsic.principalPoint[0], depthIntrinsic.principalPoint[1], depthIntrinsic.focalLength[0], depthIntrinsic.focalLength[1]);
    RCLCPP_INFO(node_->get_logger(), "Depth Intrinsic settled");
    camera_info_received_ = true;
    camera_info_sub_.reset();
}

void RetailManipulator::state_machine_scan_once()
{
    RCLCPP_INFO(node_->get_logger(), "state_machine started, version: scan once");
    mission_state = missionState::PROCESSING;
    detailed_info = detailInfo::IN_STATE_MACHINE;
    int count = 0;
    auto wake_msg = std::make_shared<std_msgs::msg::Bool>();
    while(mission_state != missionState::SUCCESS)
    {
        RCLCPP_INFO(node_->get_logger(), "current need to grasp %d objects", grasp_num_);
        RCLCPP_INFO(node_->get_logger(), "current goal objects size is %d", goal_objects_.size());
        RCLCPP_INFO(node_->get_logger(), "current mission_state is %s", missionStateEnumToString(mission_state).c_str());
        if(count >= 3)
        {
            mission_state = missionState::FAIL;
            detailed_info = detailInfo::SCAN_NOT_SEEN;
            wake_msg->data = false;
            yolo_wake_pub_->publish(*wake_msg);
            RCLCPP_INFO(node_->get_logger(), "publish to let yolo sleep!");
            pose_estimator_->endPoseEstimation();
            update_stop();
            robot_state = STANDBY;
            // break;
        }
        if(grasp_num_ == 0)
        {
            mission_state = missionState::SUCCESS;
            detailed_info = detailInfo::MISSION_SUCCESS;
            robot_state = STANDBY;
            // break;
        }
        if(goal_objects_.size() == 0 && grasp_num_ > 0)
        {
            mission_state = missionState::FAIL;
            robot_state = STANDBY;
            // break;
        }
        auto wake_msg = std::make_shared<std_msgs::msg::Bool>();
        switch (robot_state)
        {
            case SCAN:
                scan(count);
                count++;
                if(object_state == seen::NOT_SEEN)
                {
                    robot_state = SCAN;
                }
                else
                {
                    robot_state = GRASP;
                    grasp_num_ = grasp_count(goal_objects_.size());
                }
                wake_msg->data = false;
                yolo_wake_pub_->publish(*wake_msg);
                RCLCPP_INFO(node_->get_logger(), "publish to let yolo sleep!");
                pose_estimator_->endPoseEstimation();
                update_stop();
                break;
            case GRASP:
                grasp();
                break;
            case RELEASE:
                release();
                break;
            case STANDBY:
                standby();
                break;
            case GRASP_FAIL:
                // foced_go_back();
                if(holding_)
                {
                    robot_state = RELEASE;
                }
                else
                {
                    goal_objects_.erase(goal_objects_.begin());
                    if (goal_objects_.empty()) 
                    {
                        robot_state = STANDBY;
                    }
                    else
                    {
                        robot_state = GRASP;
                    }
                }
                break;
            case RELEASE_FAIL:
                if(holding_)
                {
                    robot_state = RELEASE;
                }
                else
                {
                    robot_state = STANDBY;
                }
                break;
            default:
                mission_state == missionState::FAIL;
                object_state = seen::NOT_SEEN;
                break;
        }
        if(mission_state == missionState::FAIL)
        {
            robot_state = STANDBY;
            break;
        }
    }
    if(mission_state == missionState::SUCCESS)
    {
        standby();
        goal_objects_.clear();
    }
    grasp_num_ = -1;
}

void RetailManipulator::state_machine_scan_multi()
{
    RCLCPP_INFO(node_->get_logger(), "state_machine started, version: scan multiple times");
    mission_state = missionState::PROCESSING;
    detailed_info = detailInfo::IN_STATE_MACHINE;
    int count = 0;
    int failed_times = 0;
    int release_fail_count = 0;
    auto wake_msg = std::make_shared<std_msgs::msg::Bool>();
    while(mission_state != missionState::SUCCESS)
    {
        // RCLCPP_INFO(node_->get_logger(), "current need to grasp %d objects", grasp_num_);
        RCLCPP_INFO(node_->get_logger(), "current goal objects size is %d", goal_objects_.size());
        RCLCPP_INFO(node_->get_logger(), "current mission_state is %s", missionStateEnumToString(mission_state).c_str());
        if(count >= 3)
        {
            mission_state = missionState::FAIL;
            detailed_info = detailInfo::SCAN_NOT_SEEN;
            wake_msg->data = false;
            yolo_wake_pub_->publish(*wake_msg);
            RCLCPP_INFO(node_->get_logger(), "publish to let yolo sleep!");
            pose_estimator_->endPoseEstimation();
            update_stop();
            robot_state = STANDBY;
            // break;
        }
        if(grasp_num_ == 0)
        {
            mission_state = missionState::SUCCESS;
            detailed_info = detailInfo::MISSION_SUCCESS;
            robot_state = STANDBY;
            // break;
        }
        if(goal_objects_.size() == 0 && grasp_num_ > 0 && count == 2 || goal_objects_.size() == 0 && grasp_num_ > 0 && failed_times == 2)
        {
            mission_state = missionState::FAIL;
            robot_state = STANDBY;
            // break;
        }
        if(enable_escape_)
        {
            if(release_fail_count >= max_release_times_)
            {
                get_rid_of_obstacle(release_fail_count);
            }
        }
        auto request = std::make_shared<std_srvs::srv::Empty::Request>();
        auto wake_msg = std::make_shared<std_msgs::msg::Bool>();
        switch (robot_state)
        {
            case SCAN:
                // auto request = std::make_shared<std_srvs::srv::Empty::Request>();
                octomap_client_->async_send_request(request);
                RCLCPP_INFO(node_->get_logger(), "Clear Octomap!");
                if(!goal_objects_.empty())
                    goal_objects_.clear();
                if(!pose_estimator_->bottles.empty())
                    pose_estimator_->bottles.clear();
                scan(count);
                count++;
                if(object_state == seen::NOT_SEEN)
                {
                    robot_state = SCAN;
                }
                else
                {
                    robot_state = GRASP;
                    grasp_num_ = grasp_count(goal_objects_.size());
                    RCLCPP_INFO(node_->get_logger(), "current need to grasp %d objects", grasp_num_);
                    count = 0;
                    object_state = seen::NOT_SEEN;
                }
                wake_msg->data = false;
                yolo_wake_pub_->publish(*wake_msg);
                RCLCPP_INFO(node_->get_logger(), "publish to let yolo sleep!");
                pose_estimator_->endPoseEstimation();
                update_stop();
                break;
            case GRASP:
                grasp();
                break;
            case RELEASE:
                release(release_fail_count);
                break;
            case STANDBY:
                standby();
                break;
            case GRASP_FAIL:
                RCLCPP_INFO(node_->get_logger(), "!!!!! GRASP FAIL !!!!!");
                if(holding_)
                {
                    robot_state = RELEASE;
                }
                else
                {
                    goal_objects_.erase(goal_objects_.begin());
                    if (goal_objects_.empty()) 
                    {
                        robot_state = STANDBY;
                        failed_times++;
                    }
                    else
                    {
                        robot_state = GRASP;
                    }
                }
                break;
            case RELEASE_FAIL:
                if(holding_)
                {
                    release_fail_count++;
                    robot_state = RELEASE;
                }
                else
                {
                    release_fail_count++;
                    robot_state = STANDBY;
                }
                break;
            default:
                mission_state == missionState::FAIL;
                object_state = seen::NOT_SEEN;
                break;
        }
        if(mission_state == missionState::FAIL)
        {
            robot_state = STANDBY;
            break;
        }
    }
    if(mission_state == missionState::SUCCESS)
    {
        standby();
        goal_objects_.clear();
    }
    grasp_num_ = -1;
}

void RetailManipulator::action_execute(const std::shared_ptr<GoalHandleAction> goal_handle)
{
    auto request = std::make_shared<std_srvs::srv::Empty::Request>();
    octomap_client_->async_send_request(request);
    RCLCPP_INFO(node_->get_logger(), "Clear Octomap!");
    RCLCPP_INFO(node_->get_logger(), "Executing goal");
    const auto goal = goal_handle->get_goal();
    auto result = std::make_shared<RvAction::Result>();
    object_type_ = goal->obj_type;
    RCLCPP_INFO(node_->get_logger(), "obj_type is %s", object_type_.c_str());
    obj_num_ = goal->obj_num;
    object_pose_in_map_ = goal->pose;
    RCLCPP_INFO(node_->get_logger(), "object_pose_in_map_ transform in map x is %f", object_pose_in_map_.position.x);
    RCLCPP_INFO(node_->get_logger(), "object_pose_in_map_ transform in map y is %f", object_pose_in_map_.position.y);
    RCLCPP_INFO(node_->get_logger(), "object_pose_in_map_ transform in map z is %f", object_pose_in_map_.position.z);
    RCLCPP_INFO(node_->get_logger(), "object_pose_in_map_ orientation in map x is %f", object_pose_in_map_.orientation.x);
    RCLCPP_INFO(node_->get_logger(), "object_pose_in_map_ orientation in map y is %f", object_pose_in_map_.orientation.y);
    RCLCPP_INFO(node_->get_logger(), "object_pose_in_map_ orientation in map z is %f", object_pose_in_map_.orientation.z);
    RCLCPP_INFO(node_->get_logger(), "object_pose_in_map_ orientation in map w is %f", object_pose_in_map_.orientation.w);
    robot_state = state::SCAN;
    convertObjectPose(object_pose_in_map_);
    set_object_floor(object_pose_in_map_);
    setArmTransformStamped();
    transformTowardsGoods(object_pose_);
    std::cout << object_floor << std::endl;
    gripper_open();
    if(scan_times == "once")
    {
        state_machine_scan_once();
    }
    else if(scan_times == "multi")
    {
        state_machine_scan_multi();
    }
    pose_estimator_->clearBottles();
    if(mission_state == missionState::SUCCESS)
    {
      result->mission_result = "SUCCESS";
      result->success_num = grasped_num_;
      result->detail = detailInfoEnumToString(detailed_info) + detail;
      goal_handle->succeed(result);
      RCLCPP_INFO(node_->get_logger(), "Goal succeeded");
    }
    else if(mission_state == missionState::FAIL)
    {
      result->mission_result = "FAIL";
      result->success_num = grasped_num_;
      result->detail = detailInfoEnumToString(detailed_info) + detail;
      goal_handle->abort(result);
      RCLCPP_INFO(node_->get_logger(), "Goal failed");
    }
    grasped_num_ = 0;
}

int RetailManipulator::grasp_count(int current_seen_num)
{
    int result;
    if(current_seen_num >= obj_num_)
    {
        result = obj_num_;
    }
    else
    {
        result = current_seen_num;
        detail = " Currently through detection, robot arm only see " + std::to_string(current_seen_num) + " " + object_type_;
    }
    RCLCPP_INFO(node_->get_logger(), "current grasp num is %d", result);
    return result;
}

void RetailManipulator::set_object_floor(geometry_msgs::msg::Pose map_pose)
{
    double first_height = first_floor_bottom_height_ + 0.325;
    double second_height = second_floor_bottom_height_ + 0.325;
    double third_height = third_floor_bottom_height_ + 0.325;
    if(map_pose.position.z >= first_height && map_pose.position.z < second_height)
    {
        object_floor = floor::FIRST_FLOOR;
    }
    else if (map_pose.position.z >= second_height && map_pose.position.z < third_height)
    {
        object_floor = floor::SECOND_FLOOR;
    }
}

void RetailManipulator::getObjectFloor(GoalObject& obj)
{
    // geometry_msgs::msg::Pose obj_map_pose;
    // tf2::doTransform(obj.GoalPos, obj_map_pose, armTransformStamped);
    // RCLCPP_WARN(node_->get_logger(), "current obj in map: x %f  y %f  z %f", obj_map_pose.position.x, obj_map_pose.position.y, obj_map_pose.position.z);
    if(obj.GoalPos.position.z >= first_floor_bottom_height_ && obj.GoalPos.position.z < first_floor_bottom_height_+0.2)
        obj.floor_ = floor::FIRST_FLOOR;
    else if (obj.GoalPos.position.z >= second_floor_bottom_height_ && obj.GoalPos.position.z < second_floor_bottom_height_+0.2)
        obj.floor_ = floor::SECOND_FLOOR;
    else if (obj.GoalPos.position.z >= third_floor_bottom_height_)
        obj.floor_ = floor::THIRD_FLOOR;
    else
    {
        obj.floor_ = floor::INVALID_FLOOR;
        RCLCPP_WARN(node_->get_logger(), "current obj in arm_base_link: x %f  y %f  z %f,  floor is INVALID!", obj.GoalPos.position.x, obj.GoalPos.position.y, obj.GoalPos.position.z);
    }
}

geometry_msgs::msg::Pose RetailManipulator::calnewpose_xyz(geometry_msgs::msg::Pose goal, double x, double y, double z)
{
    geometry_msgs::msg::Pose result;
    tf2::Transform delta_pose;
    delta_pose.setOrigin(tf2::Vector3(x, y, z));
    delta_pose.setRotation(tf2::Quaternion(0, 0, 0, 1));

    tf2::Transform target_pose;
    target_pose.setOrigin(tf2::Vector3(goal.position.x, goal.position.y, goal.position.z));
    target_pose.setRotation(tf2::Quaternion(goal.orientation.x, goal.orientation.y, goal.orientation.z, goal.orientation.w));

    tf2::Transform result_pose;
    result_pose = target_pose * delta_pose;

    result.position.x = result_pose.getOrigin().getX();
    result.position.y = result_pose.getOrigin().getY();
    result.position.z = result_pose.getOrigin().getZ();
    result.orientation.x = result_pose.getRotation().getX();
    result.orientation.y = result_pose.getRotation().getY();
    result.orientation.z = result_pose.getRotation().getZ();
    result.orientation.w = result_pose.getRotation().getW();

    return result;
}

geometry_msgs::msg::Pose RetailManipulator::transformToEndEffPose(geometry_msgs::msg::Pose & pose_link8)
{
    geometry_msgs::msg::Pose result;
    tf2::Transform link8to00_pose;
    link8to00_pose.setOrigin(tf2::Vector3(0.0, 0.0, 0.0));
    link8to00_pose.setRotation(tf2::Quaternion(0, -0.707108, 0, 0.707105));
    tf2::Transform origin_pose;
    origin_pose.setOrigin(tf2::Vector3(pose_link8.position.x, pose_link8.position.y, pose_link8.position.z));
    origin_pose.setRotation(tf2::Quaternion(pose_link8.orientation.x, pose_link8.orientation.y, pose_link8.orientation.z, pose_link8.orientation.w));
    tf2::Transform result_pose;
    result_pose = origin_pose * link8to00_pose;

    result.position.x = result_pose.getOrigin().getX();
    result.position.y = result_pose.getOrigin().getY();
    result.position.z = result_pose.getOrigin().getZ();
    result.orientation.x = result_pose.getRotation().getX();
    result.orientation.y = result_pose.getRotation().getY();
    result.orientation.z = result_pose.getRotation().getZ();
    result.orientation.w = result_pose.getRotation().getW();
    return result;
}

void RetailManipulator::waitForCompletionOrStop()
{
    std::unique_lock<std::mutex> lock(traj_mutex_);
    cv_.wait(lock, [this] { return traj_flag_ || cancel; });

    if (cancel)
    {
        move_group_->stop();
    }
    traj_flag_ = false; // 重置标志位

}

void RetailManipulator::trajResultCallback(const moveit_msgs::action::ExecuteTrajectory_Result::SharedPtr msg)
{
    RCLCPP_INFO(node_->get_logger(), "****************************current trajectory finish********************");
    std::lock_guard<std::mutex> lock(traj_mutex_);
    if (msg->error_code.val == moveit_msgs::msg::MoveItErrorCodes::SUCCESS)
    {
        traj_flag_ = true;
        cv_.notify_all();
        RCLCPP_INFO(node_->get_logger(), "MoveIt action succeeded!");
    }
    else
    {
        RCLCPP_WARN(node_->get_logger(), "MoveIt action failed with error code %d", msg->error_code.val);
    }
    // for (const auto &status : msg->status_list)
    // {
    //     if (status.status == action_msgs::msg::GoalStatus::STATUS_SUCCEEDED)
    //     {
    //         traj_flag_ = true;
    //         cv_.notify_all();
    //         break;
    //     }
    // }
}

bool RetailManipulator::successfully_execute(geometry_msgs::msg::Pose begin, geometry_msgs::msg::Pose end)
{
    bool flag = false;
    RCLCPP_INFO(node_->get_logger(), "begin transform in arm_base_link x is %f", begin.position.x);
    RCLCPP_INFO(node_->get_logger(), "begin transform y is %f", begin.position.y);
    RCLCPP_INFO(node_->get_logger(), "begin transform z is %f", begin.position.z);
    RCLCPP_INFO(node_->get_logger(), "end transform in arm_base_link x is %f", end.position.x);
    RCLCPP_INFO(node_->get_logger(), "end transform y is %f", end.position.y);
    RCLCPP_INFO(node_->get_logger(), "end transform z is %f", end.position.z);
    double moved_distance = std::sqrt(std::pow(begin.position.x - end.position.x, 2) + std::pow(begin.position.y - end.position.y, 2) + std::pow(begin.position.z - end.position.z, 2));
    RCLCPP_INFO(node_->get_logger(), "moved distance is %f", moved_distance);
    if(moved_distance >= 0.02)
    {
        flag = true;
    }
    else
    {
        RCLCPP_ERROR(node_->get_logger(), "Robot Arm didn't move!! Execute Fail!!");
    }
    return flag;
}

trajectory RetailManipulator::gotoDestinationAsyncMove(geometry_msgs::msg::Pose goal, std::string process)
{
    bool successfully_executed = false;
    trajectory result;
    int count = 0;
    while(result != trajectory::MOVE_SUCCESS && count < 2)
    {
        move_group_->setJointValueTarget(goal, "Link00");
        RCLCPP_INFO(node_->get_logger(), "%s goalPos transform in arm_base_link x is %f", process.c_str(), goal.position.x);
        RCLCPP_INFO(node_->get_logger(), "%s goalPos transform in arm_base_link y is %f", process.c_str(), goal.position.y);
        RCLCPP_INFO(node_->get_logger(), "%s goalPos transform in arm_base_link z is %f", process.c_str(), goal.position.z);
        RCLCPP_INFO(node_->get_logger(), "%s goalPos orientation in arm_base_link x is %f", process.c_str(), goal.orientation.x);
        RCLCPP_INFO(node_->get_logger(), "%s goalPos orientation in arm_base_link y is %f", process.c_str(), goal.orientation.y);
        RCLCPP_INFO(node_->get_logger(), "%s goalPos orientation in arm_base_link z is %f", process.c_str(), goal.orientation.z);
        RCLCPP_INFO(node_->get_logger(), "%s goalPos orientation in arm_base_link w is %f", process.c_str(), goal.orientation.w);
        // move_group_->asyncMove();
        auto before_execute = move_group_->getCurrentPose();
        auto res = move_group_->move();
        auto after_execute = move_group_->getCurrentPose();
        if(res == moveit::core::MoveItErrorCode::TIMED_OUT)
        {
            detailed_info = detailInfo::MOVEIT_TIMED_OUT;
            // do sth to try again, maybe change some angle
            result = trajectory::TIMED_OUT;
        }
        else if(res == moveit::core::MoveItErrorCode::SUCCESS)
        {
            if(successfully_execute(before_execute.pose, after_execute.pose))
            {
                result = trajectory::MOVE_SUCCESS;
            }
            else
            {
                result = trajectory::EXECUTE_FAIL;
            }
        }
        else
        {
            result = trajectory::EXECUTE_FAIL;
        }
        count++;
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    return result;
    // waitForCompletionOrStop();
}

trajectory RetailManipulator::gotoDestinationAsyncJointValueMove(std::vector<double> joints)
{
    bool successfully_executed = false;
    trajectory result;
    int count = 0;
    while(result != trajectory::MOVE_SUCCESS && count < 2)
    {
        move_group_->setJointValueTarget(joints);
        // move_group_->asyncMove();
        auto before_execute = move_group_->getCurrentPose();
        auto res = move_group_->move();
        auto after_execute = move_group_->getCurrentPose();
        if(res == moveit::core::MoveItErrorCode::TIMED_OUT)
        {
            detailed_info = detailInfo::MOVEIT_TIMED_OUT;
            // do sth to try again, maybe change some angle
            result = trajectory::TIMED_OUT;
        }
        else if(res == moveit::core::MoveItErrorCode::SUCCESS)
        {
            if(successfully_execute(before_execute.pose, after_execute.pose))
            {
                result = trajectory::MOVE_SUCCESS;
            }
            else
            {
                result = trajectory::EXECUTE_FAIL;
            }
        }
        else
        {
            result = trajectory::EXECUTE_FAIL;
        }
        count++;
    }
    return result;
    // waitForCompletionOrStop();
}

std::vector<geometry_msgs::msg::Pose> RetailManipulator::convertTrajectoryToPoses(const moveit_msgs::msg::RobotTrajectory& trajectory, const moveit::core::RobotStatePtr& kinematic_state, const std::string& end_effector_link) 
{
    std::vector<geometry_msgs::msg::Pose> poses;
    for (const auto& point : trajectory.joint_trajectory.points) {
        kinematic_state->setJointGroupPositions("arm", point.positions);
        const Eigen::Isometry3d& end_effector_state = kinematic_state->getGlobalLinkTransform(end_effector_link);
        geometry_msgs::msg::Pose pose = tf2::toMsg(end_effector_state);
        poses.push_back(pose);
        RCLCPP_INFO(node_->get_logger(), "convertTrajectoryToPose position x is %f, y is %f, z is %f", pose.position.x,
            pose.position.y, pose.position.z);
    }
    return poses;
}

bool RetailManipulator::arePosesCollinear(const std::vector<geometry_msgs::msg::Pose>& poses, float max_distance, double tolerance, int max_non_collinear_points) 
{
    if (poses.size() < 3) return true; // Less than 3 points are always collinear
    int length = poses.size();
    Eigen::Vector3d p0(poses[0].position.x, poses[0].position.y, poses[0].position.z);
    // Eigen::Vector3d p1(poses[1].position.x, poses[1].position.y, poses[1].position.z);
    Eigen::Vector3d pl(poses[length-1].position.x, poses[length-1].position.y, poses[length-1].position.z);
    Eigen::Vector3d direction = (pl - p0).normalized();

    int non_collinear_count = 0;

    for (size_t i = 2; i < length; ++i) {
        Eigen::Vector3d pi(poses[i].position.x, poses[i].position.y, poses[i].position.z);
        Eigen::Vector3d current_direction = (pi - p0).normalized();
        // if (!direction.isApprox(current_direction, tolerance)) 
        if (direction.dot(current_direction) < tolerance && euclideanDistancexyz(poses[0], poses[i]) > max_distance/2) 
        {
            RCLCPP_INFO(node_->get_logger(), "Dot result is %f", direction.dot(current_direction));
            non_collinear_count++;
            if (non_collinear_count > max_non_collinear_points) {
                return false;
            }
        }
    }
    return true;
}

bool RetailManipulator::arePosesCollinear(const std::vector<geometry_msgs::msg::Pose>& poses, float max_distance, float tolerance) 
{
    if (poses.size() < 3) return true; // Less than 3 points are always collinear
    float current_distance;
    for (size_t i = 0; i < poses.size(); i++)
    {
        if(i % 5 == 0)
        {
            current_distance = euclideanDistancexyz(poses[0], poses[i]);
            RCLCPP_INFO(node_->get_logger(), "current_pose position x is %f, y is %f, z is %f", poses[0].position.x,
                poses[0].position.y, poses[0].position.z);
            RCLCPP_INFO(node_->get_logger(), "traj_pose position x is %f, y is %f, z is %f", poses[i].position.x,
                poses[i].position.y, poses[i].position.z);
            if(current_distance > max_distance + tolerance)
            {
                RCLCPP_INFO(node_->get_logger(), "current_distance is %f, max_distance is %f, cannot grasp!", current_distance, max_distance);
                return false;
            }
        }
    }
    return true;
}

bool RetailManipulator::cartesianPathPlanRes(geometry_msgs::msg::Pose goal)
{
    tf2::Transform link00to8_pose;
    link00to8_pose.setOrigin(tf2::Vector3(0.0, 0.0, 0.0));
    link00to8_pose.setRotation(tf2::Quaternion(0, 0.707108, 0, 0.707105));
    tf2::Transform origin_pose;
    origin_pose.setOrigin(tf2::Vector3(goal.position.x, goal.position.y, goal.position.z));
    origin_pose.setRotation(tf2::Quaternion(goal.orientation.x, goal.orientation.y, goal.orientation.z, goal.orientation.w));
    tf2::Transform result_pose;
    result_pose = origin_pose * link00to8_pose;
    trajectory result;
    std::vector<geometry_msgs::msg::Pose> waypoints;
    geometry_msgs::msg::Pose goal2;
    if(goal_objects_[0].shape.type == rv_gpe::Type::BOTTLE)
    {
        goal2 = calnewpose_xyz(goal, x2_+0.01, y2_, z2_);
    }
    else
    {
        goal2 = calnewpose_xyz(goal, x2_, y2_, z2_);
    }
    // auto goal2 = calnewpose_xyz(goal, x2_, y2_, z2_);
    double delta_x = (goal2.position.x - goal.position.x)/4;
    double delta_y = (goal2.position.y - goal.position.y)/4;
    double delta_z = (goal2.position.z - goal.position.z)/4;
    // RCLCPP_INFO(node_->get_logger(), "delta_x is %f, delta_y is %f, delta_z is %f", delta_x, delta_y, delta_z);
    geometry_msgs::msg::Pose target_pose;
    target_pose.position.x = result_pose.getOrigin().getX();
    target_pose.position.y = result_pose.getOrigin().getY();
    target_pose.position.z = result_pose.getOrigin().getZ();
    target_pose.orientation.x = result_pose.getRotation().getX();
    target_pose.orientation.y = result_pose.getRotation().getY();
    target_pose.orientation.z = result_pose.getRotation().getZ();
    target_pose.orientation.w = result_pose.getRotation().getW();
    RCLCPP_INFO(node_->get_logger(), "target_pose position x is %f, y is %f, z is %f, orientation x is %f, y is %f, z is %f, w is %f", target_pose.position.x,
                target_pose.position.y, target_pose.position.z, target_pose.orientation.x, target_pose.orientation.y, target_pose.orientation.z, target_pose.orientation.w);
    waypoints.push_back(target_pose);            
    for(int i = 0; i < 3; i++)
    {
        target_pose.position.x += delta_x;
        target_pose.position.y += delta_y;
        target_pose.position.z += delta_z;
        waypoints.push_back(target_pose);
        RCLCPP_INFO(node_->get_logger(), "target_pose position x is %f, y is %f, z is %f, orientation x is %f, y is %f, z is %f, w is %f", target_pose.position.x,
                target_pose.position.y, target_pose.position.z, target_pose.orientation.x, target_pose.orientation.y, target_pose.orientation.z, target_pose.orientation.w);
    }
    target_pose.position.x = goal2.position.x;
    target_pose.position.y = goal2.position.y;
    target_pose.position.z = goal2.position.z;
    RCLCPP_INFO(node_->get_logger(), "target_pose position x is %f, y is %f, z is %f, orientation x is %f, y is %f, z is %f, w is %f", target_pose.position.x,
                target_pose.position.y, target_pose.position.z, target_pose.orientation.x, target_pose.orientation.y, target_pose.orientation.z, target_pose.orientation.w);
    waypoints.push_back(target_pose);
    moveit_msgs::msg::RobotTrajectory trajectory;
    const double jump_threshold = 0.0;
    const double eef_step = 0.01;
    double fraction = 0.0;
    int maxtries = 30;   
    int attempts = 0;
    auto begin_time = std::chrono::steady_clock::now();
    std::chrono::seconds::rep elapsed_seconds = 0;
    moveit::core::RobotStatePtr current_state = move_group_->getCurrentState(3.0);
    const moveit::core::JointModelGroup* joint_model_group = current_state->getJointModelGroup("arm");
    current_state->setFromIK(joint_model_group, waypoints[0]);
    move_group_->setStartState(*current_state);
    while(fraction < 1.0 && attempts < maxtries && elapsed_seconds < max_plan_time_)
    {
        // fraction = move_group_->computeCartesianPath(waypoints, eef_step, jump_threshold, trajectory, false);
        fraction = move_group_->computeCartesianPath(waypoints, eef_step, jump_threshold, trajectory, false);
        attempts++;
        auto now_time = std::chrono::steady_clock::now();
        elapsed_seconds = std::chrono::duration_cast<std::chrono::seconds>(now_time - begin_time).count();
        RCLCPP_INFO(node_->get_logger(), "compute time is %d", elapsed_seconds);
        if(attempts % 10 == 0)
            RCLCPP_INFO(node_->get_logger(), "Still trying after %d attempts...", attempts);
    }
    if(trajectory.joint_trajectory.points.empty())
        return false;
    RCLCPP_INFO(node_->get_logger(), "2nd plan (Cartesian path) (%.2f%% achieved)", fraction * 100.0);
    RCLCPP_INFO(node_->get_logger(), "joint_names number is %d, points number is %d, positions number is %d", trajectory.joint_trajectory.joint_names.size(),
                trajectory.joint_trajectory.points.size(), trajectory.joint_trajectory.points[0].positions.size());
    
    // int jointsnum = trajectory.joint_trajectory.points.size();
    // auto delta_joint = abs(trajectory.joint_trajectory.points[jointsnum - 1].positions[0] - trajectory.joint_trajectory.points[0].positions[0]);
    std::vector<geometry_msgs::msg::Pose> poses = convertTrajectoryToPoses(trajectory, kinematic_state_, "Link00");
    float distance = euclideanDistancexyz(goal, goal2);
    // if(trajectory.joint_trajectory.points.size() > 80 || delta_joint > 1 || fraction < 1.0)
    if(!arePosesCollinear(poses, distance) || fraction < 1.0)
    {
        RCLCPP_INFO(node_->get_logger(), "straight trajectory is Unexpected!!!");
        move_group_->setStartStateToCurrentState();
        return false;
    }
    else
    {
        waypoints.clear();
        poses.clear();
        attempts = 0;
        fraction = 0.0;
        elapsed_seconds = 0;
        auto goal3 = calnewpose_xyz(goal2, x3_, y3_, z3_);
        origin_pose.setOrigin(tf2::Vector3(goal2.position.x, goal2.position.y, goal2.position.z));
        origin_pose.setRotation(tf2::Quaternion(goal2.orientation.x, goal2.orientation.y, goal2.orientation.z, goal2.orientation.w));
        result_pose = origin_pose * link00to8_pose;
        delta_x = (goal3.position.x - goal2.position.x)/4;
        delta_y = (goal3.position.y - goal2.position.y)/4;
        delta_z = (goal3.position.z - goal2.position.z)/4;
        target_pose.position.x = result_pose.getOrigin().getX();
        target_pose.position.y = result_pose.getOrigin().getY();
        target_pose.position.z = result_pose.getOrigin().getZ();
        target_pose.orientation.x = result_pose.getRotation().getX();
        target_pose.orientation.y = result_pose.getRotation().getY();
        target_pose.orientation.z = result_pose.getRotation().getZ();
        target_pose.orientation.w = result_pose.getRotation().getW();
        waypoints.push_back(target_pose);            
        RCLCPP_INFO(node_->get_logger(), "target_pose position x is %f, y is %f, z is %f, orientation x is %f, y is %f, z is %f, w is %f", target_pose.position.x,
                target_pose.position.y, target_pose.position.z, target_pose.orientation.x, target_pose.orientation.y, target_pose.orientation.z, target_pose.orientation.w);
        for(int i = 0; i < 3; i++)
        {
            target_pose.position.x += delta_x;
            target_pose.position.y += delta_y;
            target_pose.position.z += delta_z;
            waypoints.push_back(target_pose);
            RCLCPP_INFO(node_->get_logger(), "target_pose position x is %f, y is %f, z is %f, orientation x is %f, y is %f, z is %f, w is %f", target_pose.position.x,
                    target_pose.position.y, target_pose.position.z, target_pose.orientation.x, target_pose.orientation.y, target_pose.orientation.z, target_pose.orientation.w);
        }
        target_pose.position.x = goal3.position.x;
        target_pose.position.y = goal3.position.y;
        target_pose.position.z = goal3.position.z;
        RCLCPP_INFO(node_->get_logger(), "target_pose position x is %f, y is %f, z is %f, orientation x is %f, y is %f, z is %f, w is %f", target_pose.position.x,
                    target_pose.position.y, target_pose.position.z, target_pose.orientation.x, target_pose.orientation.y, target_pose.orientation.z, target_pose.orientation.w);
        waypoints.push_back(target_pose);
        moveit::core::RobotStatePtr current_state = move_group_->getCurrentState(3.0);
        const moveit::core::JointModelGroup* joint_model_group = current_state->getJointModelGroup("arm");
        current_state->setFromIK(joint_model_group, waypoints[0]);
        move_group_->setStartState(*current_state);
        moveit_msgs::msg::RobotTrajectory trajectory2;
        begin_time = std::chrono::steady_clock::now();
        while(fraction < 1.0 && attempts < maxtries && elapsed_seconds < max_plan_time_)
        {
            // fraction = move_group_->computeCartesianPath(waypoints, eef_step, jump_threshold, trajectory, false);
            fraction = move_group_->computeCartesianPath(waypoints, eef_step, jump_threshold, trajectory2, false);
            attempts++;
            auto now_time = std::chrono::steady_clock::now();
            elapsed_seconds = std::chrono::duration_cast<std::chrono::seconds>(now_time - begin_time).count();
            if(attempts % 10 == 0)
                RCLCPP_INFO(node_->get_logger(), "Still trying after %d attempts...", attempts);
        }
        RCLCPP_INFO(node_->get_logger(), "3rd plan (Cartesian path) (%.2f%% achieved)", fraction * 100.0);
        RCLCPP_INFO(node_->get_logger(), "joint_names number is %d, points number is %d, positions number is %d", trajectory2.joint_trajectory.joint_names.size(),
                    trajectory2.joint_trajectory.points.size(), trajectory2.joint_trajectory.points[0].positions.size());
        
        // jointsnum = trajectory2.joint_trajectory.points.size();
        // delta_joint = abs(trajectory2.joint_trajectory.points[jointsnum - 1].positions[0] - trajectory2.joint_trajectory.points[0].positions[0]);
        poses = convertTrajectoryToPoses(trajectory2, kinematic_state_, "Link00");
        distance = euclideanDistancexyz(goal2, goal3);
        // if(trajectory2.joint_trajectory.points.size() > 80 || delta_joint > 1 || fraction < 1.0)
        if(!arePosesCollinear(poses, distance) || fraction < 1.0)
        {
            RCLCPP_INFO(node_->get_logger(), "straight trajectory is Unexpected!!!");
            move_group_->setStartStateToCurrentState();
            return false;
        }
        else
        {
            waypoints.clear();
            poses.clear();
            attempts = 0;
            fraction = 0.0;
            elapsed_seconds = 0;
            auto goal4 = calnewpose_xyz(goal3, x4_, y4_, z4_);
            origin_pose.setOrigin(tf2::Vector3(goal3.position.x, goal3.position.y, goal3.position.z));
            origin_pose.setRotation(tf2::Quaternion(goal3.orientation.x, goal3.orientation.y, goal3.orientation.z, goal3.orientation.w));
            result_pose = origin_pose * link00to8_pose;
            delta_x = (goal4.position.x - goal3.position.x)/4;
            delta_y = (goal4.position.y - goal3.position.y)/4;
            delta_z = (goal4.position.z - goal3.position.z)/4;
            target_pose.position.x = result_pose.getOrigin().getX();
            target_pose.position.y = result_pose.getOrigin().getY();
            target_pose.position.z = result_pose.getOrigin().getZ();
            target_pose.orientation.x = result_pose.getRotation().getX();
            target_pose.orientation.y = result_pose.getRotation().getY();
            target_pose.orientation.z = result_pose.getRotation().getZ();
            target_pose.orientation.w = result_pose.getRotation().getW();
            waypoints.push_back(target_pose);          
            RCLCPP_INFO(node_->get_logger(), "target_pose position x is %f, y is %f, z is %f, orientation x is %f, y is %f, z is %f, w is %f", target_pose.position.x,
                target_pose.position.y, target_pose.position.z, target_pose.orientation.x, target_pose.orientation.y, target_pose.orientation.z, target_pose.orientation.w);  
            for(int i = 0; i < 3; i++)
            {
                target_pose.position.x += delta_x;
                target_pose.position.y += delta_y;
                target_pose.position.z += delta_z;
                waypoints.push_back(target_pose);
                RCLCPP_INFO(node_->get_logger(), "target_pose position x is %f, y is %f, z is %f, orientation x is %f, y is %f, z is %f, w is %f", target_pose.position.x,
                        target_pose.position.y, target_pose.position.z, target_pose.orientation.x, target_pose.orientation.y, target_pose.orientation.z, target_pose.orientation.w);
            }
            target_pose.position.x = goal4.position.x;
            target_pose.position.y = goal4.position.y;
            target_pose.position.z = goal4.position.z;
            RCLCPP_INFO(node_->get_logger(), "target_pose position x is %f, y is %f, z is %f, orientation x is %f, y is %f, z is %f, w is %f", target_pose.position.x,
                        target_pose.position.y, target_pose.position.z, target_pose.orientation.x, target_pose.orientation.y, target_pose.orientation.z, target_pose.orientation.w);
            waypoints.push_back(target_pose);
            moveit_msgs::msg::RobotTrajectory trajectory3;
            begin_time = std::chrono::steady_clock::now();
            moveit::core::RobotStatePtr current_state = move_group_->getCurrentState(3.0);
            const moveit::core::JointModelGroup* joint_model_group = current_state->getJointModelGroup("arm");
            current_state->setFromIK(joint_model_group, waypoints[0]);
            move_group_->setStartState(*current_state);
            while(fraction < 1.0 && attempts < maxtries && elapsed_seconds < max_plan_time_)
            {
                // fraction = move_group_->computeCartesianPath(waypoints, eef_step, jump_threshold, trajectory, false);
                fraction = move_group_->computeCartesianPath(waypoints, eef_step, jump_threshold, trajectory3, false);
                attempts++;
                auto now_time = std::chrono::steady_clock::now();
                elapsed_seconds = std::chrono::duration_cast<std::chrono::seconds>(now_time - begin_time).count();
                if(attempts % 10 == 0)
                    RCLCPP_INFO(node_->get_logger(), "Still trying after %d attempts...", attempts);
            }
            RCLCPP_INFO(node_->get_logger(), "4st plan (Cartesian path) (%.2f%% achieved)", fraction * 100.0);
            RCLCPP_INFO(node_->get_logger(), "joint_names number is %d, points number is %d, positions number is %d", trajectory3.joint_trajectory.joint_names.size(),
                        trajectory3.joint_trajectory.points.size(), trajectory3.joint_trajectory.points[0].positions.size());
            
            // jointsnum = trajectory3.joint_trajectory.points.size();
            // delta_joint = abs(trajectory3.joint_trajectory.points[jointsnum - 1].positions[0] - trajectory3.joint_trajectory.points[0].positions[0]);
            poses = convertTrajectoryToPoses(trajectory3, kinematic_state_, "Link00");
            distance = euclideanDistancexyz(goal3, goal4);
            // if(trajectory3.joint_trajectory.points.size() > 80 || delta_joint > 1 || fraction < 1.0)
            if(!arePosesCollinear(poses, distance) || fraction < 1.0)
            {
                RCLCPP_INFO(node_->get_logger(), "straight trajectory is Unexpected!!!");
                move_group_->setStartStateToCurrentState();
                return false;
            }
            else
            {
                move_group_->setStartStateToCurrentState();
                return true;
            }
        }
    }
}

trajectory RetailManipulator::gotoDestinationAsyncCartesianPath(geometry_msgs::msg::Pose goal, geometry_msgs::msg::Pose goal2, std::string process, bool obstacle_avoidance, float max_fraction)
{
    tf2::Transform link00to8_pose;
    link00to8_pose.setOrigin(tf2::Vector3(0.0, 0.0, 0.0));
    link00to8_pose.setRotation(tf2::Quaternion(0, 0.707108, 0, 0.707105));
    tf2::Transform origin_pose;
    origin_pose.setOrigin(tf2::Vector3(goal.position.x, goal.position.y, goal.position.z));
    origin_pose.setRotation(tf2::Quaternion(goal.orientation.x, goal.orientation.y, goal.orientation.z, goal.orientation.w));
    tf2::Transform result_pose;
    result_pose = origin_pose * link00to8_pose;
    trajectory result;
    std::vector<geometry_msgs::msg::Pose> waypoints;
    
    double delta_x = (goal2.position.x - goal.position.x)/4;
    double delta_y = (goal2.position.y - goal.position.y)/4;
    double delta_z = (goal2.position.z - goal.position.z)/4;
    RCLCPP_INFO(node_->get_logger(), "delta_x is %f, delta_y is %f, delta_z is %f", delta_x, delta_y, delta_z);
    geometry_msgs::msg::Pose target_pose;
    target_pose.position.x = result_pose.getOrigin().getX();
    target_pose.position.y = result_pose.getOrigin().getY();
    target_pose.position.z = result_pose.getOrigin().getZ();
    target_pose.orientation.x = result_pose.getRotation().getX();
    target_pose.orientation.y = result_pose.getRotation().getY();
    target_pose.orientation.z = result_pose.getRotation().getZ();
    target_pose.orientation.w = result_pose.getRotation().getW();
    RCLCPP_INFO(node_->get_logger(), "target_pose position x is %f, y is %f, z is %f, orientation x is %f, y is %f, z is %f, w is %f", target_pose.position.x,
                target_pose.position.y, target_pose.position.z, target_pose.orientation.x, target_pose.orientation.y, target_pose.orientation.z, target_pose.orientation.w);
    waypoints.push_back(target_pose);            
    for(int i = 0; i < 3; i++)
    {
        target_pose.position.x += delta_x;
        target_pose.position.y += delta_y;
        target_pose.position.z += delta_z;
        waypoints.push_back(target_pose);
        RCLCPP_INFO(node_->get_logger(), "target_pose position x is %f, y is %f, z is %f, orientation x is %f, y is %f, z is %f, w is %f", target_pose.position.x,
                target_pose.position.y, target_pose.position.z, target_pose.orientation.x, target_pose.orientation.y, target_pose.orientation.z, target_pose.orientation.w);
    }
    target_pose.position.x = goal2.position.x;
    target_pose.position.y = goal2.position.y;
    target_pose.position.z = goal2.position.z;
    RCLCPP_INFO(node_->get_logger(), "target_pose position x is %f, y is %f, z is %f, orientation x is %f, y is %f, z is %f, w is %f", target_pose.position.x,
                target_pose.position.y, target_pose.position.z, target_pose.orientation.x, target_pose.orientation.y, target_pose.orientation.z, target_pose.orientation.w);
    waypoints.push_back(target_pose);
    moveit_msgs::msg::RobotTrajectory final_trajectory;
    int count = 0;
    while(count < 2)
    {
        // Cartesian Path
        moveit_msgs::msg::RobotTrajectory trajectory;
        const double jump_threshold = 0.0;
        const double eef_step = 0.01;
        double fraction = 0.0;
        int maxtries = 30;   
        int attempts = 0;
        while(fraction < 1.0 && attempts < maxtries)
        {
            // fraction = move_group_->computeCartesianPath(waypoints, eef_step, jump_threshold, trajectory, false);
            fraction = move_group_->computeCartesianPath(waypoints, eef_step, jump_threshold, trajectory, obstacle_avoidance);
            attempts++;
            
            if(attempts % 10 == 0)
                RCLCPP_INFO(node_->get_logger(), "Still trying after %d attempts...", attempts);
        }
        RCLCPP_INFO(node_->get_logger(), "Visualizing %s plan (Cartesian path) (%.2f%% achieved)", process.c_str(), fraction * 100.0);
        RCLCPP_INFO(node_->get_logger(), "joint_names number is %d, points number is %d, positions number is %d", trajectory.joint_trajectory.joint_names.size(),
                    trajectory.joint_trajectory.points.size(), trajectory.joint_trajectory.points[0].positions.size());
        
        int jointsnum = trajectory.joint_trajectory.points.size();
        for(int i = 0; i < trajectory.joint_trajectory.joint_names.size(); i++)
        {
            RCLCPP_INFO(node_->get_logger(), "current joint:");
            for(int j = 0; j < trajectory.joint_trajectory.points.size(); j++)
            {
                RCLCPP_INFO(node_->get_logger(), "joint name: %s: position is %f, velocity is %f,  acceleration is %f", 
                    trajectory.joint_trajectory.joint_names[i].c_str(), trajectory.joint_trajectory.points[j].positions[i],
                    trajectory.joint_trajectory.points[j].velocities[j], trajectory.joint_trajectory.points[j].accelerations[i]);
            }
        }
        // auto delta_joint = abs(trajectory.joint_trajectory.points[jointsnum - 1].positions[0] - trajectory.joint_trajectory.points[0].positions[0]);
        std::vector<geometry_msgs::msg::Pose> poses = convertTrajectoryToPoses(trajectory, kinematic_state_, "Link00");
        // if(trajectory.joint_trajectory.points.size() > 80 || delta_joint > 1 || fraction < max_fraction)
        float threshold = euclideanDistancexyz(goal, goal2);
        if(!arePosesCollinear(poses, threshold) || fraction < max_fraction)
        {
            RCLCPP_INFO(node_->get_logger(), "straight trajectory is Unexpected!!!");
            result = trajectory::UNEXPECTED_TRAJ;
            count++;
            waypoints.clear();
            delta_x = (goal2.position.x - goal.position.x)/2;
            delta_y = (goal2.position.y - goal.position.y)/2;
            delta_z = (goal2.position.z - goal.position.z)/2;
            target_pose.position.x = result_pose.getOrigin().getX();
            target_pose.position.y = result_pose.getOrigin().getY();
            target_pose.position.z = result_pose.getOrigin().getZ();
            target_pose.orientation.x = result_pose.getRotation().getX();
            target_pose.orientation.y = result_pose.getRotation().getY();
            target_pose.orientation.z = result_pose.getRotation().getZ();
            target_pose.orientation.w = result_pose.getRotation().getW();
            RCLCPP_INFO(node_->get_logger(), "target_pose position x is %f, y is %f, z is %f, orientation x is %f, y is %f, z is %f, w is %f", target_pose.position.x,
                        target_pose.position.y, target_pose.position.z, target_pose.orientation.x, target_pose.orientation.y, target_pose.orientation.z, target_pose.orientation.w);
            waypoints.push_back(target_pose);            
            for(int i = 0; i < 1; i++)
            {
                target_pose.position.x += delta_x;
                target_pose.position.y += delta_y;
                target_pose.position.z += delta_z;
                waypoints.push_back(target_pose);
                RCLCPP_INFO(node_->get_logger(), "target_pose position x is %f, y is %f, z is %f, orientation x is %f, y is %f, z is %f, w is %f", target_pose.position.x,
                        target_pose.position.y, target_pose.position.z, target_pose.orientation.x, target_pose.orientation.y, target_pose.orientation.z, target_pose.orientation.w);
            }
            target_pose.position.x = goal2.position.x;
            target_pose.position.y = goal2.position.y;
            target_pose.position.z = goal2.position.z;
            RCLCPP_INFO(node_->get_logger(), "target_pose position x is %f, y is %f, z is %f, orientation x is %f, y is %f, z is %f, w is %f", target_pose.position.x,
                        target_pose.position.y, target_pose.position.z, target_pose.orientation.x, target_pose.orientation.y, target_pose.orientation.z, target_pose.orientation.w);
            waypoints.push_back(target_pose);
        }
        else
        {
            final_trajectory = trajectory;
            break;
        }
    }     
    if(count == 3)
    {
        return result;
    }

    auto before_execute = move_group_->getCurrentPose();
    auto res = move_group_->execute(final_trajectory);
    auto after_execute = move_group_->getCurrentPose();
    if(res == moveit::core::MoveItErrorCode::TIMED_OUT)
    {
        detailed_info = detailInfo::MOVEIT_TIMED_OUT;
        // do sth to try again, maybe change some angle
        result = trajectory::TIMED_OUT;
    }
    else if(res == moveit::core::MoveItErrorCode::SUCCESS)
    {
        if(successfully_execute(before_execute.pose, after_execute.pose))
        {
            result = trajectory::MOVE_SUCCESS;
        }
        else
        {
            result = trajectory::EXECUTE_FAIL;
        }
    }
    else
    {
        detailed_info = detailInfo::MOVEIT_EXECUTE_FAIL;
        result = trajectory::EXECUTE_FAIL;
    }
    return result;
}


std::vector<GoalObject>::iterator RetailManipulator::getObjectById(int objId)
{
    auto it = std::find_if(goal_objects_.begin(), goal_objects_.end(), [objId] (GoalObject j) { return j.objId == objId; }); 
    return it;
}

float RetailManipulator::euclideanDistance(const geometry_msgs::msg::Pose& pose) 
{
    return std::sqrt(pose.position.x * pose.position.x + 
                     pose.position.y * pose.position.y);
}

float RetailManipulator::euclideanDistancexyz(const geometry_msgs::msg::Pose& pose) 
{
    return std::sqrt(pose.position.x * pose.position.x + 
                     pose.position.y * pose.position.y +
                     pose.position.z * pose.position.z);
}

float RetailManipulator::euclideanDistancexyz(const geometry_msgs::msg::Pose& pose1, const geometry_msgs::msg::Pose& pose2) 
{
    return std::sqrt((pose1.position.x-pose2.position.x) * (pose1.position.x-pose2.position.x) + 
                     (pose1.position.y-pose2.position.y) * (pose1.position.y-pose2.position.y) +
                     (pose1.position.z-pose2.position.z) * (pose1.position.z-pose2.position.z));
}

bool RetailManipulator::mycompare(GoalObject a, GoalObject b)
{
    if (a.floor_ != b.floor_) {
        // Sort by FLOOR, SECOND_FLOOR first, FIRST_FLOOR second, THIRD_FLOOR last.
        return a.floor_ == SECOND_FLOOR || (a.floor_ == FIRST_FLOOR && b.floor_ == THIRD_FLOOR);
    } else {
        // When floors are the same, they are sorted by Euclidean distance, with the smaller distance coming first
        return euclideanDistance(a.GoalPos) < euclideanDistance(b.GoalPos);
    }
}

void RetailManipulator::setArmTransformStamped()
{
    try{
        armTransformStamped = tf_buffer_.lookupTransform("map", "arm_base_link",
                                                rclcpp::Time(0), rclcpp::Duration(1,0));
    }
    catch (tf2::TransformException& ex){
        RCLCPP_ERROR(node_->get_logger(), "%s",ex.what());
    }
    RCLCPP_INFO(node_->get_logger(), "armTransformStamped transform x is %f", armTransformStamped.transform.translation.x);
    RCLCPP_INFO(node_->get_logger(), "armTransformStamped transform y is %f", armTransformStamped.transform.translation.y);
    RCLCPP_INFO(node_->get_logger(), "armTransformStamped transform z is %f", armTransformStamped.transform.translation.z);
    RCLCPP_INFO(node_->get_logger(), "armTransformStamped orientation x is %f", armTransformStamped.transform.rotation.x);
    RCLCPP_INFO(node_->get_logger(), "armTransformStamped orientation y is %f", armTransformStamped.transform.rotation.y);
    RCLCPP_INFO(node_->get_logger(), "armTransformStamped orientation z is %f", armTransformStamped.transform.rotation.z);
    RCLCPP_INFO(node_->get_logger(), "armTransformStamped orientation w is %f", armTransformStamped.transform.rotation.w);
}

void RetailManipulator::convertObjectPose(geometry_msgs::msg::Pose map_pose)
{
    try{
        mapTransformStamped = tf_buffer_.lookupTransform("arm_base_link", "map",
                                                rclcpp::Time(0), rclcpp::Duration(1,0));
    }
    catch (tf2::TransformException& ex){
        RCLCPP_ERROR(node_->get_logger(), "%s",ex.what());
    }
    RCLCPP_INFO(node_->get_logger(), "mapTransformStamped transform x is %f", mapTransformStamped.transform.translation.x);
    RCLCPP_INFO(node_->get_logger(), "mapTransformStamped transform y is %f", mapTransformStamped.transform.translation.y);
    RCLCPP_INFO(node_->get_logger(), "mapTransformStamped transform z is %f", mapTransformStamped.transform.translation.z);
    RCLCPP_INFO(node_->get_logger(), "mapTransformStamped orientation x is %f", mapTransformStamped.transform.rotation.x);
    RCLCPP_INFO(node_->get_logger(), "mapTransformStamped orientation y is %f", mapTransformStamped.transform.rotation.y);
    RCLCPP_INFO(node_->get_logger(), "mapTransformStamped orientation z is %f", mapTransformStamped.transform.rotation.z);
    RCLCPP_INFO(node_->get_logger(), "mapTransformStamped orientation w is %f", mapTransformStamped.transform.rotation.w);
    tf2::doTransform(map_pose, object_pose_, mapTransformStamped);
    RCLCPP_INFO(node_->get_logger(), "object_pose_ in arm_base_link x %f, y %f, z %f, orientation x is %f, y is %f, z is %f",
                object_pose_.position.x, object_pose_.position.y, object_pose_.position.z, object_pose_.orientation.x, object_pose_.orientation.y,
                object_pose_.orientation.z, object_pose_.orientation.w);
        
}

bool RetailManipulator::readJointsFromYaml(std::string path)
{
    YAML::Node config = YAML::LoadFile(path);
    // read joints
    release_joints.push_back(config["release_joints"]["joint1"].as<double>());
    release_joints.push_back(config["release_joints"]["joint2"].as<double>());
    release_joints.push_back(config["release_joints"]["joint3"].as<double>());
    release_joints.push_back(config["release_joints"]["joint4"].as<double>());
    release_joints.push_back(config["release_joints"]["joint5"].as<double>());
    release_joints.push_back(config["release_joints"]["joint6"].as<double>());
    standby_joints.push_back(config["standby_joints"]["joint1"].as<double>());
    standby_joints.push_back(config["standby_joints"]["joint2"].as<double>());
    standby_joints.push_back(config["standby_joints"]["joint3"].as<double>());
    standby_joints.push_back(config["standby_joints"]["joint4"].as<double>());
    standby_joints.push_back(config["standby_joints"]["joint5"].as<double>());
    standby_joints.push_back(config["standby_joints"]["joint6"].as<double>());
    scan_first_floor_joints.push_back(config["scan_first_floor_joints"]["joint1"].as<double>());
    scan_first_floor_joints.push_back(config["scan_first_floor_joints"]["joint2"].as<double>());
    scan_first_floor_joints.push_back(config["scan_first_floor_joints"]["joint3"].as<double>());
    scan_first_floor_joints.push_back(config["scan_first_floor_joints"]["joint4"].as<double>());
    scan_first_floor_joints.push_back(config["scan_first_floor_joints"]["joint5"].as<double>());
    scan_first_floor_joints.push_back(config["scan_first_floor_joints"]["joint6"].as<double>());
    scan_second_floor_joints.push_back(config["scan_second_floor_joints"]["joint1"].as<double>());
    scan_second_floor_joints.push_back(config["scan_second_floor_joints"]["joint2"].as<double>());
    scan_second_floor_joints.push_back(config["scan_second_floor_joints"]["joint3"].as<double>());
    scan_second_floor_joints.push_back(config["scan_second_floor_joints"]["joint4"].as<double>());
    scan_second_floor_joints.push_back(config["scan_second_floor_joints"]["joint5"].as<double>());
    scan_second_floor_joints.push_back(config["scan_second_floor_joints"]["joint6"].as<double>());
    scan_third_floor_joints.push_back(config["scan_third_floor_joints"]["joint1"].as<double>());
    scan_third_floor_joints.push_back(config["scan_third_floor_joints"]["joint2"].as<double>());
    scan_third_floor_joints.push_back(config["scan_third_floor_joints"]["joint3"].as<double>());
    scan_third_floor_joints.push_back(config["scan_third_floor_joints"]["joint4"].as<double>());
    scan_third_floor_joints.push_back(config["scan_third_floor_joints"]["joint5"].as<double>());
    scan_third_floor_joints.push_back(config["scan_third_floor_joints"]["joint6"].as<double>());
    return true;
}

bool RetailManipulator::readParamFromYaml(std::string path)
{
    YAML::Node config = YAML::LoadFile(path);
    // read params
    x1_ = config["grasp_param"]["x1"].as<float>();
    y1_ = config["grasp_param"]["y1"].as<float>();
    z1_ = config["grasp_param"]["z1"].as<float>();
    x2_ = config["grasp_param"]["x2"].as<float>();
    y2_ = config["grasp_param"]["y2"].as<float>();
    z2_ = config["grasp_param"]["z2"].as<float>();
    x3_ = config["grasp_param"]["x3"].as<float>();
    y3_ = config["grasp_param"]["y3"].as<float>();
    z3_ = config["grasp_param"]["z3"].as<float>();
    x4_ = config["grasp_param"]["x4"].as<float>();
    y4_ = config["grasp_param"]["y4"].as<float>();
    z4_ = config["grasp_param"]["z4"].as<float>();
    robot_base_length_ = config["robot_base"]["length"].as<float>();
    robot_base_width_ = config["robot_base"]["width"].as<float>();
    robot_base_height_ = config["robot_base"]["height"].as<float>();
    release_box_length_ = config["release_box"]["length"].as<float>();
    release_box_width_ = config["release_box"]["width"].as<float>();
    release_box_height_ = config["release_box"]["height"].as<float>();
    first_floor_bottom_height_ = config["height_param"]["first_floor_bottom_height"].as<float>();
    second_floor_bottom_height_ = config["height_param"]["second_floor_bottom_height"].as<float>();
    third_floor_bottom_height_ = config["height_param"]["third_floor_bottom_height"].as<float>();
    RCLCPP_INFO(node_->get_logger(), "params inited");
    try { 
        bool dbg_flag = config["dbg_param"]["save_img"].as<bool>();
        RCLCPP_INFO(node_->get_logger(), "dbg param inited");
        pose_estimator_->setDbgMotion(dbg_flag);
        RCLCPP_INFO(node_->get_logger(), "pose estimator dbg modtion start");
    } catch (const std::exception &e)
    {
        std::cout << e.what() << std::endl;
    }
    obstacle_avoidance_ = config["obstacle_avoidance"].as<bool>();
    if(config["gripper_type"].as<std::string>() == "softgripper")
    {
        gripper_type = gripperType::SOFTGRIPPER;
    }
    else if(config["gripper_type"].as<std::string>() == "hardgripper")
    {
        gripper_type = gripperType::HARDGRIPPER;
    }
    scan_times = config["scan_times"].as<std::string>();
    forced_grasp_height_ = config["forced_grasp_height"].as<float>();
    max_plan_time_ = config["attempts"]["max_plan_time"].as<int>();
    max_release_times_ = config["attempts"]["max_release_times"].as<int>();
    up_down_theta_ = config["scan_theta"]["up_down_theta"].as<float>();
    left_right_theta_ = config["scan_theta"]["left_right_theta"].as<float>();
    actual_scan_theta_ = config["scan_theta"]["actual_scan_theta"].as<float>();
    transform_topic_name_ = config["point_cloud"]["transform_topic_name"].as<std::string>();
    enable_transform_ = config["point_cloud"]["enable_transform"].as<bool>();
    enable_escape_ = config["enable_escape"].as<bool>();
    first_floor_farthest_threshold_ = config["distance_filter"]["first_floor_farthest_threshold"].as<float>();
    first_floor_nearest_threshold_ = config["distance_filter"]["first_floor_nearest_threshold"].as<float>();
    second_floor_farthest_threshold_ = config["distance_filter"]["second_floor_farthest_threshold"].as<float>();
    second_floor_nearest_threshold_ = config["distance_filter"]["second_floor_nearest_threshold"].as<float>();
    item_obstacle_height_ = config["item_model_shape"]["item_obstacle_height"].as<float>();
    item_obstacle_radius_= config["item_model_shape"]["item_obstacle_radius"].as<float>();
    scan_obstacle_speed_ = config["speed_factor"]["scan_obstacle_speed"].as<float>();
    other_speed_ = config["speed_factor"]["other_speed"].as<float>();
    RCLCPP_INFO(node_->get_logger(), "configs loaded!");
    return true;
}

void RetailManipulator::update_start()
{
    update_running = true;
    update_thread = std::thread(&RetailManipulator::sort_object_list, this);
    update_thread.detach();
}

void RetailManipulator::update_stop()
{
    update_running = false;
}

// Function to calculate perpendicular quaternion orientation
tf2::Quaternion RetailManipulator::calculatePerpendicularOrientation(const tf2::Quaternion& lineOrientation, const tf2::Vector3 & point) 
{   
    // Convert quaternion to a 3x3 rotation matrix
    tf2::Matrix3x3 rotationMatrix(lineOrientation);

    // Extract the direction vector of the line from the rotation matrix
    tf2::Vector3 lineDirection = rotationMatrix.getColumn(0); // Assuming the line direction is along the x-axis
    RCLCPP_INFO(node_->get_logger(), "lineDirection x is %f, y is %f, z is %f", lineDirection.x(), lineDirection.y(), lineDirection.z());
    // Calculate the vector from the origin to the given point
    tf2::Vector3 pointDirection = point;

    // Calculate the cross product to get the perpendicular vector

    tf2::Vector3 perpendicularDirection = lineDirection.cross(tf2::Vector3(0, 0, 1));
    perpendicularDirection.normalize();
    RCLCPP_INFO(node_->get_logger(), "perpendicularDirection x is %f, y is %f, z is %f", perpendicularDirection.x(), perpendicularDirection.y(), perpendicularDirection.z());
    tf2::Vector3 toPoint = point - tf2::Vector3(0, 0, 0);
    RCLCPP_INFO(node_->get_logger(), "toPoint x is %f, y is %f, z is %f", toPoint.x(), toPoint.y(), toPoint.z());
    
    if(perpendicularDirection.dot(toPoint) < 0)
    {
        perpendicularDirection = -perpendicularDirection;
    }
    RCLCPP_INFO(node_->get_logger(), "perpendicularDirection x is %f, y is %f, z is %f", perpendicularDirection.x(), perpendicularDirection.y(), perpendicularDirection.z());
    
    // Create a quaternion from the perpendicular direction
    tf2::Quaternion perpendicularOrientation;
    perpendicularOrientation.setRPY(0, 0, atan2(perpendicularDirection.y(), perpendicularDirection.x()));

    return perpendicularOrientation;
}

void RetailManipulator::transformTowardsGoods(geometry_msgs::msg::Pose & goods_arm_pose)
{
    // tf2::Quaternion goods_quater_tomap = calculatePerpendicularOrientation(tf2::Quaternion(goods_map_pose.orientation.x, goods_map_pose.orientation.y, goods_map_pose.orientation.z, goods_map_pose.orientation.w), 
    //         tf2::Vector3(goods_arm_pose.position.x, goods_arm_pose.position.y, goods_arm_pose.position.z));
    tf2::Quaternion goods_quater_tomap = calculatePerpendicularOrientation(tf2::Quaternion(goods_arm_pose.orientation.x, goods_arm_pose.orientation.y, goods_arm_pose.orientation.z, goods_arm_pose.orientation.w), 
            tf2::Vector3(goods_arm_pose.position.x, goods_arm_pose.position.y, goods_arm_pose.position.z));
    // tf2::Transform map_to_arm;
    // map_to_arm.setOrigin(tf2::Vector3(0.0, 0.0, 0.0));
    // map_to_arm.setRotation(tf2::Quaternion(mapTransformStamped.transform.rotation.x, mapTransformStamped.transform.rotation.y, mapTransformStamped.transform.rotation.z, mapTransformStamped.transform.rotation.w));
    // tf2::Transform goods_tomap;
    // goods_tomap.setOrigin(tf2::Vector3(0.0, 0.0, 0.0));
    // goods_tomap.setRotation(goods_quater_tomap);
    // tf2::Transform result_pose;
    // result_pose = map_to_arm * goods_tomap;
    pose_estimator_->setApproximateOrientation(goods_quater_tomap);
}

void RetailManipulator::sort_object_list()
{
    while(update_running)
    { 
        std::map<int, Bottle> candidates;
        {
            std::lock_guard<std::mutex> lk(pose_estimator_->bottles_mtx);
            candidates = pose_estimator_->bottles;
        }

        for (unsigned int i = 0; i < candidates.size(); i++)
        {
            if (candidates[i].classification == object_type_)
            {
                if (goal_objects_.empty())
                {
                    GoalObject currentObj;
                    currentObj.objId = i;
                    currentObj.classification = candidates[i].classification;
                    currentObj.GoalPos = candidates[i].pose;
                    currentObj.confidence = candidates[i].confidence;
                    currentObj.x1 = candidates[i].x1;
                    currentObj.x2 = candidates[i].x2;
                    currentObj.y1 = candidates[i].y1;
                    currentObj.y2 = candidates[i].y2;
                    currentObj.shape = candidates[i].shape;
                    getObjectFloor(currentObj);
                    // currentObj.GoalPos.position.z += 0.0125;
                    if(currentObj.floor_ == FIRST_FLOOR)
                        currentObj.GoalPos.position.z = first_floor_bottom_height_ + forced_grasp_height_;
                    else if(currentObj.floor_ == SECOND_FLOOR)
                        currentObj.GoalPos.position.z = second_floor_bottom_height_ + forced_grasp_height_;
                    RCLCPP_INFO(node_->get_logger(), "currentObj height is %f!", currentObj.GoalPos.position.z);
                    // here is a hardcoded rule: only first and second floors will be processed
                    if (currentObj.floor_ == FIRST_FLOOR || currentObj.floor_ == SECOND_FLOOR)
                    {
                        if(euclideanDistancexyz(currentObj.GoalPos) > first_floor_nearest_threshold_ && euclideanDistancexyz(currentObj.GoalPos) < first_floor_farthest_threshold_ && currentObj.floor_ == FIRST_FLOOR)
                            goal_objects_.push_back(currentObj);
                        else if(euclideanDistancexyz(currentObj.GoalPos) > second_floor_nearest_threshold_ && euclideanDistancexyz(currentObj.GoalPos) < second_floor_farthest_threshold_ && currentObj.floor_ == SECOND_FLOOR)
                            goal_objects_.push_back(currentObj);
                    }
                }
                else
                {
                    auto it = getObjectById(i);
                    if (it != goal_objects_.end()) // if current id object already in list
                    {
                        it->GoalPos = candidates[i].pose;
                        it->confidence = candidates[i].confidence;
                        it->x1 = candidates[i].x1;
                        it->x2 = candidates[i].x2;
                        it->y1 = candidates[i].y1;
                        it->y2 = candidates[i].y2;
                    }
                    else
                    {
                        GoalObject currentObj;
                        currentObj.objId = i;
                        currentObj.classification = candidates[i].classification;
                        currentObj.GoalPos = candidates[i].pose;
                        currentObj.confidence = candidates[i].confidence;
                        currentObj.x1 = candidates[i].x1;
                        currentObj.x2 = candidates[i].x2;
                        currentObj.y1 = candidates[i].y1;
                        currentObj.y2 = candidates[i].y2;
                        getObjectFloor(currentObj);
                        // currentObj.GoalPos.position.z += 0.0125;
                        if(currentObj.floor_ == FIRST_FLOOR)
                            currentObj.GoalPos.position.z = first_floor_bottom_height_ + forced_grasp_height_;
                        else if(currentObj.floor_ == SECOND_FLOOR)
                            currentObj.GoalPos.position.z = second_floor_bottom_height_ + forced_grasp_height_;
                        RCLCPP_INFO(node_->get_logger(), "currentObj height is %f!", currentObj.GoalPos.position.z);
                        // here is a hardcoded rule: only first and second floors will be processed
                        if (currentObj.floor_ == FIRST_FLOOR || currentObj.floor_ == SECOND_FLOOR)
                        {
                            if(euclideanDistancexyz(currentObj.GoalPos) > first_floor_nearest_threshold_ && euclideanDistancexyz(currentObj.GoalPos) < first_floor_farthest_threshold_ && currentObj.floor_ == FIRST_FLOOR)
                                goal_objects_.push_back(currentObj);
                            else if(euclideanDistancexyz(currentObj.GoalPos) > second_floor_nearest_threshold_ && euclideanDistancexyz(currentObj.GoalPos) < second_floor_farthest_threshold_ && currentObj.floor_ == SECOND_FLOOR)
                                goal_objects_.push_back(currentObj);
                        }
                    }
                }
            }
        }
        if (goal_objects_.empty())
            object_state = seen::NOT_SEEN;
        else
            object_state = seen::SEEN;
        // sort object list
        std::sort(goal_objects_.begin(), goal_objects_.end(), RetailManipulator::mycompare);
        for (int k = 0; k < goal_objects_.size(); k++)
        {
            RCLCPP_INFO(node_->get_logger(), "current object pose x %f, y %f, z %f, floor is %s, class is %s, id is %d, x1 is %d, y1 is %d, x2 is %d, y2 is %d",
                goal_objects_[k].GoalPos.position.x, goal_objects_[k].GoalPos.position.y, goal_objects_[k].GoalPos.position.z,
                floorEnumToString(goal_objects_[k].floor_).c_str(),
                goal_objects_[k].classification.c_str(), goal_objects_[k].objId, goal_objects_[k].x1, goal_objects_[k].y1, goal_objects_[k].x2, goal_objects_[k].y2);
        }

        if(object_state == seen::SEEN)
        {
            RCLCPP_INFO(node_->get_logger(), "object seen!");
            break;
        }
        else
            RCLCPP_INFO(node_->get_logger(), "object not seen!");
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    } 
}

bool RetailManipulator::add_groud_as_collision()
{
    moveit_msgs::msg::CollisionObject collision_object;
    collision_object.header.frame_id = move_group_->getPlanningFrame();
    collision_object.id = "groud";

    shape_msgs::msg::SolidPrimitive primitive;
    primitive.type = primitive.BOX;
    primitive.dimensions.resize(3);
    primitive.dimensions[primitive.BOX_X] = 2.0;
    primitive.dimensions[primitive.BOX_Y] = 2.0;
    primitive.dimensions[primitive.BOX_Z] = 0.2;

    geometry_msgs::msg::Pose robot_base_pose;
    robot_base_pose.position.x= 0;
    robot_base_pose.position.y= 0;
    robot_base_pose.position.z = -0.25;
    robot_base_pose.orientation.x = 0;
    robot_base_pose.orientation.y = 0;
    robot_base_pose.orientation.z = 1;
    robot_base_pose.orientation.w = 0;

    collision_object.primitives.push_back(primitive);
    collision_object.primitive_poses.push_back(robot_base_pose);
    collision_object.operation = collision_object.ADD;

    std::vector<moveit_msgs::msg::CollisionObject> collision_objects;
    collision_objects.push_back(collision_object);

    bool result = planning_scene_interface_.applyCollisionObjects(collision_objects);
    if(result)
    {
        RCLCPP_INFO(node_->get_logger(), "successfully add groud collision");
    }
    else
    {
        RCLCPP_INFO(node_->get_logger(), "fail to add groud collision");
    }
    return result;
}

bool RetailManipulator::add_robotBase_as_collision()
{
    moveit_msgs::msg::CollisionObject collision_object;
    collision_object.header.frame_id = move_group_->getPlanningFrame();
    collision_object.id = "robot_base_forarm";
    RCLCPP_INFO(node_->get_logger(), "moveit planning frame is %s", collision_object.header.frame_id.c_str());
    shape_msgs::msg::SolidPrimitive primitive;
    primitive.type = primitive.BOX;
    primitive.dimensions.resize(3);
    primitive.dimensions[primitive.BOX_X] = robot_base_length_;
    primitive.dimensions[primitive.BOX_Y] = robot_base_width_;
    primitive.dimensions[primitive.BOX_Z] = robot_base_height_;

    geometry_msgs::msg::Pose robot_base_pose;
    robot_base_pose.position.x= 0;
    robot_base_pose.position.y= 0;
    robot_base_pose.position.z = -robot_base_height_/2+0.01;
    robot_base_pose.orientation.x = 0;
    robot_base_pose.orientation.y = 0;
    robot_base_pose.orientation.z = 1;
    robot_base_pose.orientation.w = 0;

    collision_object.primitives.push_back(primitive);
    collision_object.primitive_poses.push_back(robot_base_pose);
    collision_object.operation = collision_object.ADD;

    std::vector<moveit_msgs::msg::CollisionObject> collision_objects;
    collision_objects.push_back(collision_object);

    bool result = planning_scene_interface_.applyCollisionObjects(collision_objects);
    if(result)
    {
        RCLCPP_INFO(node_->get_logger(), "successfully add robot base collision");
    }
    else
    {
        RCLCPP_INFO(node_->get_logger(), "fail to add robot base collision");
    }
    return result;
}

bool RetailManipulator::add_releasebox_as_collision()
{
    moveit_msgs::msg::CollisionObject collision_object;
    collision_object.header.frame_id = move_group_->getPlanningFrame();
    collision_object.id = "release_box";

    shape_msgs::msg::SolidPrimitive primitive;
    primitive.type = primitive.BOX;
    primitive.dimensions.resize(3);
    primitive.dimensions[primitive.BOX_X] = release_box_width_;
    primitive.dimensions[primitive.BOX_Y] = release_box_length_;
    primitive.dimensions[primitive.BOX_Z] = release_box_height_ - 0.005;

    geometry_msgs::msg::Pose robot_base_pose;
    robot_base_pose.position.x= release_box_width_/2-robot_base_length_/2;
    robot_base_pose.position.y= 0;
    robot_base_pose.position.z = release_box_height_/2 + 0.005;
    robot_base_pose.orientation.x = 0;
    robot_base_pose.orientation.y = 0;
    robot_base_pose.orientation.z = 1;
    robot_base_pose.orientation.w = 0;

    collision_object.primitives.push_back(primitive);
    collision_object.primitive_poses.push_back(robot_base_pose);
    collision_object.operation = collision_object.ADD;

    std::vector<moveit_msgs::msg::CollisionObject> collision_objects;
    collision_objects.push_back(collision_object);

    bool result = planning_scene_interface_.applyCollisionObjects(collision_objects);
    if(result)
    {
        RCLCPP_INFO(node_->get_logger(), "successfully add release box collision");
    }
    else
    {
        RCLCPP_INFO(node_->get_logger(), "fail to add release box collision");
    }
    return result;
}

void RetailManipulator::add_cable_as_collision()
{
    geometry_msgs::msg::TransformStamped endEffectorTransformStamped;
    try{
        endEffectorTransformStamped = tf_buffer_.lookupTransform("arm_base_link", "Link00",
                                                rclcpp::Time(0), std::chrono::seconds(2));
    }
    catch (tf2::TransformException& ex){
        RCLCPP_ERROR(node_->get_logger(), "%s",ex.what());
    }
    geometry_msgs::msg::Pose arm_base_pose;
    arm_base_pose.position.x = 0.0;
    arm_base_pose.position.y = 0.0;
    arm_base_pose.position.z = 0.0;
    arm_base_pose.orientation.x = 0.0;
    arm_base_pose.orientation.y = 0.0;
    arm_base_pose.orientation.z = 0.0;
    arm_base_pose.orientation.w = 1.0;
    geometry_msgs::msg::Pose end_effector_pose;
    tf2::doTransform(arm_base_pose, end_effector_pose, endEffectorTransformStamped);
    RCLCPP_INFO(node_->get_logger(), "end_effector_pose position x is %f, y is %f, z is %f, orientation x is %f, y i %f, z is %f, w is %f", end_effector_pose.position.x,
            end_effector_pose.position.y, end_effector_pose.position.z, end_effector_pose.orientation.x, end_effector_pose.orientation.y, end_effector_pose.orientation.z, end_effector_pose.orientation.w);
    geometry_msgs::msg::Pose gripper_cable_pose = calnewpose_xyz(end_effector_pose, -0.03, 0.00, -0.055);
    gripper_cable.link_name = "Link00";
    /* The header must contain a valid TF frame*/
    gripper_cable.object.header.frame_id = move_group_->getPlanningFrame();
    /* set object id */
    gripper_cable.object.id = "gripper_cable";

    shape_msgs::msg::SolidPrimitive cable_primitive;
    cable_primitive.type = cable_primitive.BOX;
    cable_primitive.dimensions.resize(3);
    cable_primitive.dimensions[cable_primitive.BOX_X] = 0.06;
    cable_primitive.dimensions[cable_primitive.BOX_Y] = 0.08;
    cable_primitive.dimensions[cable_primitive.BOX_Z] = 0.028;

    gripper_cable.object.primitives.push_back(cable_primitive);
    gripper_cable.object.primitive_poses.push_back(gripper_cable_pose);
    gripper_cable.object.operation = gripper_cable.object.ADD;

    gripper_cable.touch_links = std::vector<std::string>{"Link00"};

    planning_scene_interface_.applyAttachedCollisionObject(gripper_cable);
    RCLCPP_INFO(node_->get_logger(), "successfully attach cable collision");
}

void RetailManipulator::add_target_object_as_collision(geometry_msgs::msg::Pose obj_pose)
{
    moveit_msgs::msg::CollisionObject collision_object;
    collision_object.header.frame_id = move_group_->getPlanningFrame();
    collision_object.id = "object";

    shape_msgs::msg::SolidPrimitive primitive;
    primitive.type = primitive.CYLINDER;
    primitive.dimensions.resize(2);
    /* Setting height of cylinder. */
    primitive.dimensions[0] = item_obstacle_height_;
    /* Setting radius of cylinder. */
    primitive.dimensions[1] = item_obstacle_radius_;

    collision_object.primitives.push_back(primitive);
    collision_object.primitive_poses.push_back(obj_pose);
    collision_object.operation = collision_object.ADD;

    std::vector<moveit_msgs::msg::CollisionObject> collision_objects;
    collision_objects.push_back(collision_object);

    planning_scene_interface_.addCollisionObjects(collision_objects);
    RCLCPP_INFO(node_->get_logger(), "successfully add collision object");
}

void RetailManipulator::attach_extension_to_gripper()
{
    geometry_msgs::msg::TransformStamped endEffectorTransformStamped;
    try{
        endEffectorTransformStamped = tf_buffer_.lookupTransform("arm_base_link", "Link00",
                                                rclcpp::Time(0), std::chrono::seconds(2));
    }
    catch (tf2::TransformException& ex){
        RCLCPP_ERROR(node_->get_logger(), "%s",ex.what());
    }
    geometry_msgs::msg::Pose arm_base_pose;
    arm_base_pose.position.x = 0.0;
    arm_base_pose.position.y = 0.0;
    arm_base_pose.position.z = 0.0;
    arm_base_pose.orientation.x = 0.0;
    arm_base_pose.orientation.y = 0.0;
    arm_base_pose.orientation.z = 0.0;
    arm_base_pose.orientation.w = 1.0;
    geometry_msgs::msg::Pose end_effector_pose;
    tf2::doTransform(arm_base_pose, end_effector_pose, endEffectorTransformStamped);
    RCLCPP_INFO(node_->get_logger(), "end_effector_pose position x is %f, y is %f, z is %f, orientation x is %f, y i %f, z is %f, w is %f", end_effector_pose.position.x,
            end_effector_pose.position.y, end_effector_pose.position.z, end_effector_pose.orientation.x, end_effector_pose.orientation.y, end_effector_pose.orientation.z, end_effector_pose.orientation.w);
    geometry_msgs::msg::Pose left_gripper_extension_pose = calnewpose_xyz(end_effector_pose, 0.145, 0.0425, -0.01);
    geometry_msgs::msg::Pose right_gripper_extension_pose = calnewpose_xyz(end_effector_pose, 0.145, -0.0425, -0.01);
    left_gripper_extension.link_name = "Link00";
    /* The header must contain a valid TF frame*/
    left_gripper_extension.object.header.frame_id = move_group_->getPlanningFrame();
    /* set object id */
    left_gripper_extension.object.id = "left_gripper_extension";

    right_gripper_extension.link_name = "Link00";
    /* The header must contain a valid TF frame*/
    right_gripper_extension.object.header.frame_id = move_group_->getPlanningFrame();
    /* set object id */
    right_gripper_extension.object.id = "right_gripper_extension";

    shape_msgs::msg::SolidPrimitive left_primitive;
    left_primitive.type = left_primitive.BOX;
    left_primitive.dimensions.resize(3);
    left_primitive.dimensions[left_primitive.BOX_X] = 0.075;
    left_primitive.dimensions[left_primitive.BOX_Y] = 0.002;
    left_primitive.dimensions[left_primitive.BOX_Z] = 0.02;

    shape_msgs::msg::SolidPrimitive right_primitive;
    right_primitive.type = right_primitive.BOX;
    right_primitive.dimensions.resize(3);
    right_primitive.dimensions[right_primitive.BOX_X] = 0.075;
    right_primitive.dimensions[right_primitive.BOX_Y] = 0.002;
    right_primitive.dimensions[right_primitive.BOX_Z] = 0.02;

    left_gripper_extension.object.primitives.push_back(left_primitive);
    left_gripper_extension.object.primitive_poses.push_back(left_gripper_extension_pose);
    left_gripper_extension.object.operation = left_gripper_extension.object.ADD;

    left_gripper_extension.touch_links = std::vector<std::string>{"Link00"};

    planning_scene_interface_.applyAttachedCollisionObject(left_gripper_extension);

    right_gripper_extension.object.primitives.push_back(right_primitive);
    right_gripper_extension.object.primitive_poses.push_back(right_gripper_extension_pose);
    right_gripper_extension.object.operation = right_gripper_extension.object.ADD;

    right_gripper_extension.touch_links = std::vector<std::string>{"Link00"};

    planning_scene_interface_.applyAttachedCollisionObject(right_gripper_extension);
}

moveit_msgs::msg::AttachedCollisionObject RetailManipulator::attach_object_to_baselink(geometry_msgs::msg::Pose obj_pose)
{
    moveit_msgs::msg::AttachedCollisionObject attached_object;
    attached_object.link_name = "arm_base_link";
    /* The header must contain a valid TF frame*/
    attached_object.object.header.frame_id = move_group_->getPlanningFrame();
    /* set object id */
    attached_object.object.id = "object";

    shape_msgs::msg::SolidPrimitive primitive;
    primitive.type = primitive.CYLINDER;
    primitive.dimensions.resize(2);
    /* Setting height of cylinder. */
    primitive.dimensions[0] = item_obstacle_height_;
    /* Setting radius of cylinder. */
    primitive.dimensions[1] = item_obstacle_radius_;

    attached_object.object.primitives.push_back(primitive);
    attached_object.object.primitive_poses.push_back(obj_pose);
    attached_object.object.operation = attached_object.object.ADD;

    attached_object.touch_links = std::vector<std::string>{"Link00"};

    planning_scene_interface_.applyAttachedCollisionObject(attached_object);
    RCLCPP_INFO(node_->get_logger(), "successfully attach object to arm base link");
    return attached_object;
}

moveit_msgs::msg::AttachedCollisionObject RetailManipulator::attach_object_to_gripper(geometry_msgs::msg::Pose bottle_pos)
{
    moveit_msgs::msg::AttachedCollisionObject attached_object;
    attached_object.link_name = "Link00";
    /* The header must contain a valid TF frame*/
    attached_object.object.header.frame_id = move_group_->getPlanningFrame();
    /* set object id */
    attached_object.object.id = "object";

    shape_msgs::msg::SolidPrimitive primitive;
    primitive.type = primitive.CYLINDER;
    primitive.dimensions.resize(2);
    /* Setting height of cylinder. */
    primitive.dimensions[0] = item_obstacle_height_;
    /* Setting radius of cylinder. */
    primitive.dimensions[1] = item_obstacle_radius_;

    attached_object.object.primitives.push_back(primitive);
    attached_object.object.primitive_poses.push_back(bottle_pos);
    attached_object.object.operation = attached_object.object.ADD;

    attached_object.touch_links = std::vector<std::string>{"Link00"};

    planning_scene_interface_.applyAttachedCollisionObject(attached_object);
    RCLCPP_INFO(node_->get_logger(), "successfully attach object to gripper");
    return attached_object;
}

void RetailManipulator::remove_attached_object(moveit_msgs::msg::AttachedCollisionObject attached_object)
{
    std::vector<std::string> obj_ids;
    obj_ids.push_back(attached_object.object.id);
    moveit_msgs::msg::AttachedCollisionObject detach_object;
    detach_object.link_name = attached_object.link_name;
    /* The header must contain a valid TF frame*/
    detach_object.object.header.frame_id = move_group_->getPlanningFrame();
    /* The id of the object */
    detach_object.object.id = attached_object.object.id;
    detach_object.object.operation = attached_object.object.REMOVE;
    planning_scene_interface_.applyAttachedCollisionObject(detach_object);
    planning_scene_interface_.removeCollisionObjects(obj_ids);
    RCLCPP_INFO(node_->get_logger(), "successfully remove attached object");
}

void RetailManipulator::remove_target_collision_object()
{
    std::vector<std::string> obj_ids;
    obj_ids.push_back("object");
    planning_scene_interface_.removeCollisionObjects(obj_ids);
    RCLCPP_INFO(node_->get_logger(), "successfully remove collision object");
}

void RetailManipulator::connect_gripper()
{
    gripper_client = socket(AF_INET, SOCK_STREAM, 0);
    if (gripper_client == -1) {
        perror("Socket creation failed");
        return;
    }
    struct sockaddr_in server_addr;
    server_addr.sin_family = AF_INET;
    server_addr.sin_port = htons(8080);
    server_addr.sin_addr.s_addr = inet_addr("192.168.1.18");
    RCLCPP_INFO(node_->get_logger(), "connection inited");
    if (connect(gripper_client, (struct sockaddr *)&server_addr, sizeof(server_addr)) < 0) {
        perror("Connection failed");
        return;
    }

    RCLCPP_INFO(node_->get_logger(), "connected");
    // 设置set_modbus_mode
    std::string set_modbus_mode = "{\"command\":\"set_modbus_mode\",\"port\":1,\"baudrate\":9600,\"timeout\":5}\r\n";
    // 读取多个寄存器：
    std::string read_jicunqi = "{\"command\":\"write_single_register\",\"port\":1,\"address\":45,\"data\":0,\"device\":1}\r\n";
    // 设置24伏输出
    std::string set_24 = "{\"command\":\"set_tool_voltage\",\"voltage_type\":3}\r\n";
    // 设置速度
    std::string speed = "{\"command\":\"write_registers\",\"port\":1,\"address\":38,\"num\":2,\"data\":[12, 8, 0, 0],\"device\":1}\r\n";

    send(gripper_client, set_modbus_mode.c_str(), set_modbus_mode.size(), 0);
    char buffer[1024] = {0};
    recv(gripper_client, buffer, 1024, 0);
    std::string response_set_modbus_mode(buffer);

    send(gripper_client, set_24.c_str(), set_24.size(), 0);
    recv(gripper_client, buffer, 1024, 0);
    std::string response_set_24(buffer);

    send(gripper_client, read_jicunqi.c_str(), read_jicunqi.size(), 0);
    recv(gripper_client, buffer, 1024, 0);
    std::string response_read_jicunqi(buffer);

    send(gripper_client, speed.c_str(), speed.size(), 0);
    recv(gripper_client, buffer, 1024, 0);
    std::string response_speed(buffer);
    // 打印所有的响应
    std::cout << "Response set_modbus_mode: " << response_set_modbus_mode << std::endl;
    std::cout << "Response set_24: " << response_set_24 << std::endl;
    std::cout << "Response read_jicunqi: " << response_read_jicunqi << std::endl;
    std::cout << "Response speed: " << response_speed << std::endl;
}

void RetailManipulator::disconnect_gripper()
{
    close(gripper_client);
}

void RetailManipulator::gripper_close()
{
    if(gripper_type == gripperType::SOFTGRIPPER)
    {
        std::string close = "{\"command\":\"write_registers\",\"port\":1,\"address\":43,\"num\":2,\"data\":[0, 5, 26, -128],\"device\":1}\r\n";
        char buffer[1024] = {0};
        send(gripper_client, close.c_str(), close.size(), 0);
        recv(gripper_client, buffer, 1024, 0);
        std::string response_close(buffer);
        std::cout << "Response close: " << response_close << std::endl;
    }
    else if(gripper_type == gripperType::HARDGRIPPER)
    {
        rm_ros_interfaces::msg::Gripperpick pickWay;
        pickWay.force = 750;
        pickWay.speed = 1000;
        pick_pub_->publish(pickWay);
    }
    RCLCPP_INFO(node_->get_logger(),"********Gripper Start to Close***********");
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    holding_ = true;  // robot holds object
}

void RetailManipulator::gripper_open()
{
    if(gripper_type == gripperType::SOFTGRIPPER)
    {
        std::string open = "{\"command\":\"write_registers\",\"port\":1,\"address\":43,\"num\":2,\"data\":[0, 1, -122, -96],\"device\":1}\r\n";
        char buffer[1024] = {0};
        send(gripper_client, open.c_str(), open.size(), 0);
        recv(gripper_client, buffer, 1024, 0);
        std::string response_open(buffer);
        holding_ = false;  // robot release object
        std::cout << "Response open: " << response_open << std::endl;
    }
    else if(gripper_type == gripperType::HARDGRIPPER)
    {
        rm_ros_interfaces::msg::Gripperset openWay;
        openWay.position = 1000;
        set_pub_->publish(openWay);
    }
    RCLCPP_INFO(node_->get_logger(),"********Gripper Start to Open***********");
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    holding_ = false;  // robot release object
}

void RetailManipulator::foced_go_back()
{
    // RCLCPP_INFO(node_->get_logger(), "because of grasp failure, foced go back 10cm!!!");
    // geometry_msgs::msg::Pose goalPos = calnewpose_xyz(goal_objects_[0].GoalPos, x1_, y1_, z1_);
    // // auto res = gotoDestinationAsyncCartesianPath(goal_objects_[0].GoalPos, goalPos, "foced go back", false);
    // // auto res = gotoDestinationAsyncMove(goalPos, "foced go back");
    // if(res == trajectory::TIMED_OUT)
    // {
    //     detailed_info = detailInfo::MOVEIT_TIMED_OUT;
    //     RCLCPP_INFO(node_->get_logger(), "Fail to go back 10cm!!!");
    //     goalPos = calnewpose_xyz(goal_objects_[0].GoalPos, x1_, y1_, z3_);
    //     // auto res = gotoDestinationAsyncCartesianPath(goal_objects_[0].GoalPos, goalPos, "foced go back 2", false);
    //     // robot_state = state::GRASP_FAIL;
    //     // if(obstacle_avoidance_)
    //     // {
    //     //     remove_target_collision_object();
    //     //     // remove_attached_object(left_gripper_extension);
    //     //     // remove_attached_object(right_gripper_extension);
    //     // }
    //     // do sth to try again, maybe change some angle
    // }
    // else if(res == trajectory::MOVE_SUCCESS)
    // {
    //     RCLCPP_INFO(node_->get_logger(), "Successfully foced go back 10cm!!!");
    // }
    // else
    // {
    //     detailed_info = detailInfo::MOVEIT_EXECUTE_FAIL;
    //     // robot_state = state::GRASP_FAIL;
    //     RCLCPP_INFO(node_->get_logger(), "Fail to go back 10cm!!!");
    //     goalPos = calnewpose_xyz(goal_objects_[0].GoalPos, x1_, y1_, z3_);
    //     // auto res = gotoDestinationAsyncCartesianPath(goal_objects_[0].GoalPos, goalPos, "foced go back 2", false);
    // }
}

void RetailManipulator::get_rid_of_obstacle(int release_fail_times)
{
    RCLCPP_INFO(node_->get_logger(), "!!!!!! because of unexpected obstacle, need to get rid of it !!!!!!!");
    auto request = std::make_shared<std_srvs::srv::Empty::Request>();
    octomap_client_->async_send_request(request);
    RCLCPP_INFO(node_->get_logger(), "Clear Octomap!");
    std::this_thread::sleep_for(std::chrono::milliseconds(1200));
    robot_state = state::RELEASE;
    if(release_fail_times == max_release_times_)
    {
        auto current_pose = move_group_->getCurrentPose();
        auto begin_pose = transformToEndEffPose(current_pose.pose);
        auto goalPos = calnewpose_xyz(begin_pose, -0.14, 0.0, 0.07);
        RCLCPP_INFO(node_->get_logger(), "goalPos position x is %f, y is %f, z is %f, orientation x is %f, y is %f, z is %f, w is %f", goalPos.position.x,
            goalPos.position.y, goalPos.position.z, goalPos.orientation.x, goalPos.orientation.y, goalPos.orientation.z, goalPos.orientation.w);
        auto res = gotoDestinationAsyncCartesianPath(begin_pose, goalPos, "get rid of obstacles", false, 0.8);
        if(res == trajectory::TIMED_OUT)
        {
            // do sth to try again, maybe change some angle
            detailed_info = detailInfo::MOVEIT_TIMED_OUT;
            robot_state = state::RELEASE_FAIL;
        }
        else if(res == trajectory::MOVE_SUCCESS)
        {
            detailed_info = detailInfo::MISSION_SUCCESS;
            robot_state = state::RELEASE;
        }
        else
        {
            detailed_info = detailInfo::MOVEIT_EXECUTE_FAIL;
            robot_state = state::RELEASE_FAIL;
        }
    }
}

void RetailManipulator::standby()
{
    RCLCPP_INFO(node_->get_logger(), "############ STANDBY START #############");
    move_group_->setJointValueTarget(standby_joints);
    move_group_->move();
    if(grasp_num_ > 0)
    {
        RCLCPP_INFO(node_->get_logger(), "############ Ready for next GRASP #############");
        if(scan_times == "once")
        {
            robot_state = state::GRASP;
        }
        else if(scan_times == "multi")
        {
            robot_state = state::SCAN;
        }
    }
}

void RetailManipulator::face_to_object(double theta)
{
    RCLCPP_INFO(node_->get_logger(), "############ FACE TO OBJECT #############");
    // move_group_->setMaxVelocityScalingFactor(1);
    // std::vector<double> goal_joints = {theta, 1.30739, -1.31353, -0.0726444, -1.94049, -3.1637}; // wos demo
    std::vector<double> goal_joints;
    if(object_floor == floor::FIRST_FLOOR)
    {
        // goal_joints = {theta, 1.7818718318939208, -1.92168125, 0.024238051015138627, -1.7413355159759523, -0.0005758499968796969};
        goal_joints = scan_first_floor_joints;
        goal_joints[0] = theta;
    }
    else if (object_floor == floor::SECOND_FLOOR)
    {
        // goal_joints = {theta, 1.4371994510650634, -1.5770088691711426, 0.0271521999001503, -1.74969400100708, -0.0004013500007800758}; 
        goal_joints = scan_second_floor_joints;
        goal_joints[0] = theta;
    }
    move_group_->setJointValueTarget(goal_joints);
    auto res = move_group_->move();
    if(res == moveit::core::MoveItErrorCode::TIMED_OUT)
    {
        detailed_info = detailInfo::MOVEIT_TIMED_OUT;
        robot_state = state::SCAN;
        // do sth to try again, maybe change some angle
        RCLCPP_INFO(node_->get_logger(), "Fail to let arm face to object");
        return;
    }
    else if(res == moveit::core::MoveItErrorCode::SUCCESS)
    {
        RCLCPP_INFO(node_->get_logger(), "Successfully face to object");
    }
    else
    {
        detailed_info = detailInfo::MOVEIT_EXECUTE_FAIL;
        robot_state = state::SCAN;
        RCLCPP_INFO(node_->get_logger(), "Fail to let arm face to object");
        return;
    }
    // std::this_thread::sleep_for(std::chrono::milliseconds(50));
    auto wake_msg = std::make_shared<std_msgs::msg::Bool>();
    wake_msg->data = true;
    yolo_wake_pub_->publish(*wake_msg);
    RCLCPP_INFO(node_->get_logger(), "publish to wake up yolo!");
    pose_estimator_->startPoseEstimation();
    update_start();
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    RCLCPP_INFO(node_->get_logger(), "############ FACE TO OBJECT END #############");
}

void RetailManipulator::repeat_scan(double theta)
{
    RCLCPP_INFO(node_->get_logger(), "############ REPEAT SCAN #############");
    auto joints = move_group_->getCurrentJointValues();
    joints[0] = theta + actual_scan_theta_;
    move_group_->setJointValueTarget(joints);
    // move_group_->asyncMove();
    move_group_->move();
    // waitForCompletionOrStop();
    joints[0] = theta - actual_scan_theta_;
    move_group_->setJointValueTarget(joints);
    // move_group_->asyncMove();
    move_group_->move();
    // waitForCompletionOrStop();
    RCLCPP_INFO(node_->get_logger(), "############ REPEAT SCAN END #############");
}

void RetailManipulator::left_right_scan(double theta)
{
    RCLCPP_INFO(node_->get_logger(), "############ LEFT RIGHT SCAN #############");
    auto joints = move_group_->getCurrentJointValues();
    joints[0] = theta + left_right_theta_;
    if(joints[0] > 3.1)
        joints[0] = 3.1;
    RCLCPP_INFO(node_->get_logger(), "left theta is %f", joints[0]);
    move_group_->setJointValueTarget(joints);
    // move_group_->asyncMove();
    move_group_->move();
    // waitForCompletionOrStop();
    joints[0] = theta - left_right_theta_;
    if(joints[0] < -3.1)
        joints[0] = -3.1;
    RCLCPP_INFO(node_->get_logger(), "right theta is %f", joints[0]);
    move_group_->setJointValueTarget(joints);
    // move_group_->asyncMove();
    move_group_->move();
    // waitForCompletionOrStop();
    RCLCPP_INFO(node_->get_logger(), "############ LEFT RIGHT SCAN END #############");
    move_group_->setMaxVelocityScalingFactor(other_speed_);
}

void RetailManipulator::up_down_scan(double theta)
{
    RCLCPP_INFO(node_->get_logger(), "############ UP DOWN SCAN #############");
    move_group_->setMaxVelocityScalingFactor(scan_obstacle_speed_);
    // move_group_->setMaxVelocityScalingFactor(1);
    // std::vector<double> goal_joints = {theta, 1.30739, -1.31353, -0.0726444, -1.94049, -3.1637}; // wos demo
    std::vector<double> goal_joints;
    if(object_floor == floor::FIRST_FLOOR)
    {
        // goal_joints = {theta, 1.7818718318939208, -1.92168125, 0.024238051015138627, -1.7413355159759523, -0.0005758499968796969};
        goal_joints = scan_first_floor_joints;
        goal_joints[0] = theta;
    }
    else if (object_floor == floor::SECOND_FLOOR)
    {
        // goal_joints = {theta, 1.4371994510650634, -1.5770088691711426, 0.0271521999001503, -1.74969400100708, -0.0004013500007800758}; 
        goal_joints = scan_second_floor_joints;
        goal_joints[0] = theta;
    }
    move_group_->setJointValueTarget(goal_joints);
    auto res = move_group_->move();
    if(res == moveit::core::MoveItErrorCode::TIMED_OUT)
    {
        detailed_info = detailInfo::MOVEIT_TIMED_OUT;
        // robot_state = state::SCAN;
        // do sth to try again, maybe change some angle
        RCLCPP_INFO(node_->get_logger(), "Fail to let arm up and down");
        return;
    }
    else if(res == moveit::core::MoveItErrorCode::SUCCESS)
    {
        RCLCPP_INFO(node_->get_logger(), "Successfully let arm up and down");
    }
    else
    {
        detailed_info = detailInfo::MOVEIT_EXECUTE_FAIL;
        // robot_state = state::SCAN;
        RCLCPP_INFO(node_->get_logger(), "Fail to let arm up and down");
        return;
    }
    goal_joints[2] += up_down_theta_;
    move_group_->setJointValueTarget(goal_joints);
    res = move_group_->move();
    if(res == moveit::core::MoveItErrorCode::TIMED_OUT)
    {
        detailed_info = detailInfo::MOVEIT_TIMED_OUT;
        // robot_state = state::SCAN;
        // do sth to try again, maybe change some angle
        RCLCPP_INFO(node_->get_logger(), "Fail to let arm up and down");
        return;
    }
    else if(res == moveit::core::MoveItErrorCode::SUCCESS)
    {
        RCLCPP_INFO(node_->get_logger(), "Successfully let arm up and down");
    }
    else
    {
        detailed_info = detailInfo::MOVEIT_EXECUTE_FAIL;
        // robot_state = state::SCAN;
        RCLCPP_INFO(node_->get_logger(), "Fail to let arm up and down");
        return;
    }
    // goal_joints[2] -= up_down_theta_;
    // move_group_->setJointValueTarget(goal_joints);
    // res = move_group_->move();
    // if(res == moveit::core::MoveItErrorCode::TIMED_OUT)
    // {
    //     detailed_info = detailInfo::MOVEIT_TIMED_OUT;
    //     // robot_state = state::SCAN;
    //     // do sth to try again, maybe change some angle
    //     RCLCPP_INFO(node_->get_logger(), "Fail to let arm up and down");
    //     return;
    // }
    // else if(res == moveit::core::MoveItErrorCode::SUCCESS)
    // {
    //     RCLCPP_INFO(node_->get_logger(), "Successfully let arm up and down");
    // }
    // else
    // {
    //     detailed_info = detailInfo::MOVEIT_EXECUTE_FAIL;
    //     // robot_state = state::SCAN;
    //     RCLCPP_INFO(node_->get_logger(), "Fail to let arm up and down");
    //     return;
    // }
    RCLCPP_INFO(node_->get_logger(), "############ UP DOWN SCAN END #############");
}

void RetailManipulator::scan(int count)
{
    RCLCPP_INFO(node_->get_logger(), "############ SCAN START #############");
    double theta = atan2(-object_pose_.position.y, -object_pose_.position.x);
    RCLCPP_INFO(node_->get_logger(), "theta is %f", theta);
    if(count == 0)
    {
        up_down_scan(theta);
        left_right_scan(theta);
        face_to_object(theta);
        // std::this_thread::sleep_for(std::chrono::milliseconds(100000));
    }
    if(object_state == seen::NOT_SEEN)
    {
        repeat_scan(theta);
    }
    RCLCPP_INFO(node_->get_logger(), "############ SCAN END #############");
}

void RetailManipulator::grasp()
{
    RCLCPP_INFO(node_->get_logger(), "############ GRASP START #############");
    geometry_msgs::msg::Pose goalPos;
    if(obstacle_avoidance_)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(1200));
        add_target_object_as_collision(goal_objects_[0].GoalPos);
    }
    auto distance = euclideanDistancexyz(goal_objects_[0].GoalPos);
    RCLCPP_INFO(node_->get_logger(), "****** current grasping distance is %f *******", distance);
    goalPos = calnewpose_xyz(goal_objects_[0].GoalPos, x1_, y1_, z1_);
    auto res = gotoDestinationAsyncMove(goalPos, "1st grasp");
    if(res == trajectory::TIMED_OUT)
    {
        detailed_info = detailInfo::MOVEIT_TIMED_OUT;
        robot_state = state::GRASP_FAIL;
        if(obstacle_avoidance_)
        {
            remove_target_collision_object();
        }
        // do sth to try again, maybe change some angle
    }
    else if(res == trajectory::MOVE_SUCCESS)
    {
        moveit_msgs::msg::AttachedCollisionObject attach_obj;
        if(obstacle_avoidance_)
        {
            remove_target_collision_object();
            attach_obj = attach_object_to_baselink(goal_objects_[0].GoalPos);
        }
        // if(goal_objects_[0].shape.type == rv_gpe::Type::BOTTLE)
        //     x2_++;
        if(cartesianPathPlanRes(goalPos))
        {
            geometry_msgs::msg::Pose goalPos2;
            if(goal_objects_[0].shape.type == rv_gpe::Type::BOTTLE)
            {
                goalPos2 = calnewpose_xyz(goalPos, x2_+0.01, y2_, z2_);
            }
            else
            {
                goalPos2 = calnewpose_xyz(goalPos, x2_, y2_, z2_);
            }
            RCLCPP_INFO(node_->get_logger(), "goalPos2 position x is %f, y is %f, z is %f, orientation x is %f, y is %f, z is %f, w is %f", goalPos2.position.x,
                    goalPos2.position.y, goalPos2.position.z, goalPos2.orientation.x, goalPos2.orientation.y, goalPos2.orientation.z, goalPos2.orientation.w);
            res = gotoDestinationAsyncCartesianPath(goalPos, goalPos2, "2nd grasp", false, 1.0);
            if(res == trajectory::TIMED_OUT)
            {
                // do sth to try again, maybe change some angle
                detailed_info = detailInfo::MOVEIT_TIMED_OUT;
                robot_state = state::GRASP_FAIL;
                if(obstacle_avoidance_)
                {
                    remove_attached_object(attach_obj);
                }
            }
            else if(res == trajectory::MOVE_SUCCESS)
            {
                if(obstacle_avoidance_)
                {
                    remove_attached_object(attach_obj);
                }
                gripper_close();
                if(obstacle_avoidance_)
                {
                    attach_object = attach_object_to_gripper(goal_objects_[0].GoalPos);
                }
                auto current_pose = move_group_->getCurrentPose();
                auto begin_pose = transformToEndEffPose(current_pose.pose);
                auto goalPos3 = calnewpose_xyz(begin_pose, x3_, y3_, z3_);
                RCLCPP_INFO(node_->get_logger(), "goalPos3 position x is %f, y is %f, z is %f, orientation x is %f, y is %f, z is %f, w is %f", goalPos3.position.x,
                    goalPos3.position.y, goalPos3.position.z, goalPos3.orientation.x, goalPos3.orientation.y, goalPos3.orientation.z, goalPos3.orientation.w);
                res = gotoDestinationAsyncCartesianPath(begin_pose, goalPos3, "3rd grasp", false, 0.8);
                if(res == trajectory::TIMED_OUT)
                {
                    // do sth to try again, maybe change some angle
                    detailed_info = detailInfo::MOVEIT_TIMED_OUT;
                    robot_state = state::GRASP_FAIL;
                }
                else if(res == trajectory::MOVE_SUCCESS)
                {
                    current_pose = move_group_->getCurrentPose();
                    begin_pose = transformToEndEffPose(current_pose.pose);
                    auto goalPos4 = calnewpose_xyz(begin_pose, x4_, y4_, z4_);
                    RCLCPP_INFO(node_->get_logger(), "goalPos4 position x is %f, y is %f, z is %f, orientation x is %f, y is %f, z is %f, w is %f", goalPos4.position.x,
                    goalPos4.position.y, goalPos4.position.z, goalPos4.orientation.x, goalPos4.orientation.y, goalPos4.orientation.z, goalPos4.orientation.w);
                    res = gotoDestinationAsyncCartesianPath(begin_pose, goalPos4, "4st grasp", false, 0.6);
                    if(res == trajectory::TIMED_OUT)
                    {
                        // do sth to try again, maybe change some angle
                        detailed_info = detailInfo::MOVEIT_TIMED_OUT;
                        robot_state = state::GRASP_FAIL;
                    }
                    else if(res == trajectory::MOVE_SUCCESS)
                    {
                        RCLCPP_INFO(node_->get_logger(), "Successfully grasped %s", object_type_.c_str());
                        robot_state = state::RELEASE;
                    }
                    else
                    {
                        detailed_info = detailInfo::MOVEIT_EXECUTE_FAIL;
                        robot_state = state::GRASP_FAIL;
                    }
                }
                else
                {
                    detailed_info = detailInfo::MOVEIT_EXECUTE_FAIL;
                    robot_state = state::GRASP_FAIL;
                }
            }
            else
            {
                detailed_info = detailInfo::MOVEIT_EXECUTE_FAIL;
                robot_state = state::GRASP_FAIL;
                if(obstacle_avoidance_)
                {
                    remove_attached_object(attach_obj);
                }
            }
        }
        else
        {
            detailed_info = detailInfo::OUT_OF_REACH;
            robot_state = state::GRASP_FAIL;
            if(obstacle_avoidance_)
            {
                remove_attached_object(attach_obj);
            }
        }        
    }
    else
    {
        detailed_info = detailInfo::MOVEIT_EXECUTE_FAIL;
        robot_state = state::GRASP_FAIL;
        if(obstacle_avoidance_)
        {
            remove_target_collision_object();
            // remove_attached_object(left_gripper_extension);
            // remove_attached_object(right_gripper_extension);
        }
    }
    RCLCPP_INFO(node_->get_logger(), "############ GRASP END #############");
}

void RetailManipulator::release()
{
    RCLCPP_INFO(node_->get_logger(), "############ RELEASE START #############");
    // if(obstacle_avoidance_)
    // {
    //     attach_extension_to_gripper();
    // }
    move_group_->setJointValueTarget(release_joints);
    auto res = move_group_->move();
    if(res == moveit::core::MoveItErrorCode::TIMED_OUT)
    {
        detailed_info = detailInfo::MOVEIT_TIMED_OUT;
        robot_state = state::RELEASE_FAIL;
        // do sth to try again, maybe change some angle
        // if(obstacle_avoidance_)
        // {
        //     remove_attached_object(attach_object); 
        // }
    }
    else if(res == moveit::core::MoveItErrorCode::SUCCESS)
    {
        RCLCPP_INFO(node_->get_logger(), "Successfully grasp %s, and release it", object_type_.c_str());
        gripper_open();
        robot_state = state::STANDBY;
        if(scan_times == "once")
        {
            grasp_num_--;
        }
        if(scan_times == "multi")
        {
            obj_num_--;
            grasp_num_ = obj_num_;
        }
        grasped_num_++;
        if(obstacle_avoidance_)
        {
            remove_attached_object(attach_object); 
        }
        if (!goal_objects_.empty()) 
        {
            goal_objects_.erase(goal_objects_.begin());
        }
        
    }
    else
    {
        detailed_info = detailInfo::MOVEIT_EXECUTE_FAIL;
        robot_state = state::RELEASE_FAIL;
        // if(obstacle_avoidance_)
        // {
        //     remove_attached_object(attach_object); 
        // }
    }
    RCLCPP_INFO(node_->get_logger(), "############ RELEASE END #############");
}

void RetailManipulator::release(int & fail_times)
{
    RCLCPP_INFO(node_->get_logger(), "############ RELEASE START #############");
    // if(obstacle_avoidance_)
    // {
    //     attach_extension_to_gripper();
    // }
    move_group_->setJointValueTarget(release_joints);
    auto res = move_group_->move();
    if(res == moveit::core::MoveItErrorCode::TIMED_OUT)
    {
        detailed_info = detailInfo::MOVEIT_TIMED_OUT;
        robot_state = state::RELEASE_FAIL;
        // do sth to try again, maybe change some angle
        // if(obstacle_avoidance_)
        // {
        //     remove_attached_object(attach_object); 
        // }
    }
    else if(res == moveit::core::MoveItErrorCode::SUCCESS)
    {
        RCLCPP_INFO(node_->get_logger(), "Successfully grasp %s, and release it", object_type_.c_str());
        gripper_open();
        robot_state = state::STANDBY;
        if(scan_times == "once")
        {
            grasp_num_--;
        }
        if(scan_times == "multi")
        {
            obj_num_--;
            grasp_num_ = obj_num_;
        }
        grasped_num_++;
        if(obstacle_avoidance_)
        {
            remove_attached_object(attach_object); 
        }
        if (!goal_objects_.empty()) 
        {
            goal_objects_.erase(goal_objects_.begin());
        }
        fail_times = 0;
    }
    else
    {
        detailed_info = detailInfo::MOVEIT_EXECUTE_FAIL;
        robot_state = state::RELEASE_FAIL;
        // if(obstacle_avoidance_)
        // {
        //     remove_attached_object(attach_object); 
        // }
    }
    RCLCPP_INFO(node_->get_logger(), "############ RELEASE END #############");
}

void RetailManipulator::pointCloudTransfer(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
    if(robot_state == state::SCAN && enable_transform_)
    {
        pointcloud_pub_->publish(*msg);
        RCLCPP_INFO(node_->get_logger(), "Transfer pointCloud");
    }
}

// pcl::PointCloud<pcl::PointXYZ>::Ptr RetailManipulator::convertToPCL(const rv::PointCloudType<float>& rv_cloud)
// {
//     pcl::PointCloud<pcl::PointXYZ>::Ptr pcl_cloud(new pcl::PointCloud<pcl::PointXYZ>);
//     for (const auto& point : rv_cloud) {
//         pcl::PointXYZ pcl_point;
//         pcl_point.x = point[0];
//         pcl_point.y = point[1];
//         pcl_point.z = point[2];
//         pcl_cloud->points.push_back(pcl_point);
//     }
//     pcl_cloud->width = pcl_cloud->points.size();
//     pcl_cloud->height = 1;
//     pcl_cloud->is_dense = true;
//     return pcl_cloud;
// }

// rv::PointCloudType<float> RetailManipulator::convertFromPCL(const pcl::PointCloud<pcl::PointXYZ>::Ptr& pcl_cloud)
// {
//     rv::PointCloudType<float> custom_cloud;
//     for (const auto& pcl_point : pcl_cloud->points) {
//         std::array<float, 3> point = {pcl_point.x, pcl_point.y, pcl_point.z};
//         custom_cloud.push_back(point);
//     }
//     return custom_cloud;
// }

// void RetailManipulator::pointCloudFilter(const sensor_msgs::msg::Image::SharedPtr depth_img)
// {
//     cv_bridge::CvImagePtr depth_ptr = cv_bridge::toCvCopy(depth_img, enc::TYPE_16UC1);
//     cv::Mat depth = depth_ptr->image.clone();
//     // rv::PointCloudType<float> cloud = point_cloud_processing->filtPointCloud(depth, 10);
//     // pcl::PointCloud<pcl::PointXYZ>::Ptr filtered_cloud = convertToPCL(cloud);
//     pcl::PointCloud<pcl::PointXYZ>::Ptr filtered_cloud;

//     sensor_msgs::msg::PointCloud2::SharedPtr output_msg(new sensor_msgs::msg::PointCloud2);
//     pcl::toROSMsg(*filtered_cloud, *output_msg);
//     output_msg->header = depth_img->header; // Maintain header information
    
//     pointcloud_pub_->publish(*output_msg);
// }
>>>>>>> BASE      (3e2d76 robotic-service: Introduce object manipulation service)
