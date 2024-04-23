/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include <algorithm>
#include <iostream>
#include <iterator>
#include <memory>
#include <mutex>
#include <chrono>
#include <thread>

#include "lebai/robot.hh"

#include "arm_manager/arm_lebai.hpp"

namespace arm_service
{
namespace arm_manager
{

#define ARM__MOVE_ACCELERATION (1.0)
#define ARM__MOVE_SPEED (0.5)
#define ARM_MOVE_TIME (0)
#define ARM_MOVE_RADIUS (0)

ARMLebai::ARMLebai()
{
}

bool ARMLebai::arm_init(const std::string ip)
{
  lebai_sdk_ =std::make_shared<lebai::l_master::Robot>(ip,false);

  std::this_thread::sleep_for(std::chrono::seconds(1));

  if(lebai_sdk_->is_network_connected())
  {
    lebai_sdk_->start_sys();
    std::cout << "DEBUG: lebai started" << std::endl;
    return true;
  }

  std::cout << "DEBUG: lebai connect failed" << std::endl;
  return false;
}

bool ARMLebai::arm_is_connected()
{
  if (lebai_sdk_.get() == nullptr)
  {
    std::cerr << "ERROR: lebai sdk uninitialized" << std::endl;
    return false;
  }

  return lebai_sdk_->is_network_connected();
}

void ARMLebai::arm_teach_mode(const bool enable)
{
  if (lebai_sdk_.get() == nullptr)
  {
    std::cerr << "ERROR: lebai sdk uninitialized" << std::endl;
    return;
  }

  if (enable){
    lebai_sdk_->teach_mode();
    std::cout << "DEBUG: lebai teach mode enabled" << std::endl;
  }
  else {
    lebai_sdk_->end_teach_mode();
    std::cout << "DEBUG: lebai teach mode disabled" << std::endl;
  }
}

bool ARMLebai::arm_move_joint(const CartPose &pose)
{
  if (lebai_sdk_.get() == nullptr)
  {
    std::cerr << "ERROR: lebai sdk uninitialized" << std::endl;
    return false;
  }

  int result = lebai_sdk_->movej(pose,ARM__MOVE_ACCELERATION,
                  ARM__MOVE_SPEED,ARM_MOVE_TIME,ARM_MOVE_RADIUS);

  if (result <= 0) {
    std::cerr << "arm_move_joint failed:" << result << std::endl;
    return false;
  }
  lebai_sdk_->wait_move();
  std::cout << "DEBUG: lebai move joint done" << std::endl;
  return true;
}

std::vector<double> ARMLebai::arm_get_joint_positions()
{
  return lebai_sdk_->get_actual_joint_positions();
}

/* get tcp pose */
std::map<std::string, double> ARMLebai::arm_get_tcp_pose()
{
  return lebai_sdk_->get_target_tcp_pose();
}

bool ARMLebai::arm_target_reachable(const std::map<std::string, double> & pose)
{
  if (lebai_sdk_.get() == nullptr)
  {
    std::cerr << "ERROR: lebai sdk uninitialized" << std::endl;
    return false;
  }

  std::vector<double>  joints_pose;
  lebai::l_master::KinematicsInverseResp kinematic_result;

  joints_pose = this->arm_get_joint_positions();
  kinematic_result = lebai_sdk_->kinematics_inverse(pose, joints_pose);

  std::cout << "DEBUG: lebai target reachable="<< kinematic_result.ok << std::endl;
  return kinematic_result.ok;
}

void ARMLebai::arm_release()
{
  if (lebai_sdk_.get() == nullptr)
  {
    std::cerr << "ERROR: lebai sdk uninitialized" << std::endl;
    return;
  }

  lebai_sdk_->stop_sys();

  std::cout << "DEBUG: lebai release done "<< std::endl;
}

}  // namespace arm_manager
}  // namespace arm_service
