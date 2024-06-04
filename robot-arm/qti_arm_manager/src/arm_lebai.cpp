/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "arm_manager/arm_lebai.hpp"

#include <chrono>
#include <iostream>
#include <thread>

#include "lebai/robot.hh"
#include <lebai/discovery.hh>

namespace arm_service
{
namespace arm_manager
{
#define ARM__MOVE_ACCELERATION (1.0)
#define ARM__MOVE_SPEED (0.5)
#define ARM_MOVE_TIME (0)
#define ARM_MOVE_RADIUS (0)

enum lebai_state_e
{
  SYSTEM_ERROR = -1,
  BUS_ERROR = 0,
  EMERGENCY_STOP = 1,
  INITLIZING = 2,
  INITLIZED = 4,
  IDLE = 5,
  SUSPEND = 6,
  RUNNING = 7,
  UPDATING = 8,
  BOOTING = 9,
  STOPING = 10,
  TEACHNING = 11,
  STOP = 12,
};

ARMLebai::ARMLebai() {}

bool ARMLebai::arm_init(const std::string ip)
{
  lebai_sdk_ = std::make_shared<lebai::l_master::Robot>(ip, false);

  std::this_thread::sleep_for(std::chrono::seconds(1));

  if (!lebai_sdk_->is_network_connected()) {
    std::cout << "DEBUG:ip:"<< ip<< "init failed, try to get new ip" << std::endl;
    /* try to get ip automatically */
    lebai::zeroconf::Discovery discovery;
    auto lebai_data = discovery.resolve();
    std::cout << "DEBUG: get lebai ip:"<< lebai_data[0].ip_address << std::endl;
    lebai_sdk_ = std::make_shared<lebai::l_master::Robot>(lebai_data[0].ip_address, false);
  }

  if (lebai_sdk_->is_network_connected()) {
    lebai_sdk_->start_sys();
    lebai_mode_ = ARM_CONTROLLING;
    std::cout << "DEBUG: lebai started" << std::endl;
    return true;
  }

  std::cout << "DEBUG: lebai connect failed" << std::endl;
  return false;
}

bool ARMLebai::arm_is_connected()
{
  if (lebai_sdk_.get() == nullptr) {
    std::cerr << "ERROR: lebai sdk uninitialized" << std::endl;
    return false;
  }

  return lebai_sdk_->is_network_connected();
}

enum arm_control_mode_e ARMLebai::arm_get_mode()
{
  return lebai_mode_;
}

bool ARMLebai::arm_set_mode(const enum arm_control_mode_e mode)
{
  bool res = false;

  if (lebai_sdk_.get() == nullptr) {
    std::cerr << "ERROR: lebai sdk uninitialized" << std::endl;
    return false;
  }

  if (mode == lebai_mode_)
	return true;

  if (!lebai_sdk_->is_network_connected()) {
	std::cerr << "Error: lebai network connect failed"<< std::endl;
	return false;
  }

  switch (mode)
  {
    case ARM_OFFLINE:
	{
	  lebai_sdk_->stop_sys();
	  std::cout << "DEBUG: lebai set offline mode" << std::endl;
	  res = true;
	  break;
	}
	case ARM_CONTROLLING:
	{
	  if (lebai_mode_ == ARM_TEACHNING) {
		lebai_sdk_->end_teach_mode();
		std::cout << "DEBUG: lebai teach mode disabled" << std::endl;
	  }
	  else
		lebai_sdk_->start_sys();

	  std::cout << "DEBUG: lebai set controlling mode" << std::endl;
	  res = true;
	  break;
	}
	case ARM_TEACHNING:
	{
	  if (lebai_mode_ == ARM_CONTROLLING) {
		lebai_sdk_->teach_mode();
		std::cout << "DEBUG: lebai teach mode enabled" << std::endl;
		res = true;
	  } else if (lebai_mode_ == ARM_OFFLINE) {
		lebai_sdk_->start_sys();
		lebai_sdk_->teach_mode();
		std::cout << "DEBUG: lebai teach mode enabled" << std::endl;
	  }
	  else
		std::cerr << "Error: lebai teach mode enable failed " << std::endl;
	  break;
	}
	default:
	  std::cerr << "Warning: lebai unrecognize control mode"<<mode << std::endl;
  }

  lebai_mode_ = res ? mode : lebai_mode_;
  return res;
}

bool ARMLebai::arm_move_tcp_pose(const std::map<std::string, double>& pose)

{
  if (lebai_sdk_.get() == nullptr) {
    std::cerr << "ERROR: lebai sdk uninitialized" << std::endl;
    return false;
  }

  /* check arm mode */
  int arm_mode = lebai_sdk_->get_robot_mode();
  if (arm_mode != IDLE) {
    std::cout << "ERROR:arm_move_joint: lebai mode state=" << arm_mode << std::endl;
    return false;
  }

  int result = lebai_sdk_->movej(
      pose, ARM__MOVE_ACCELERATION, ARM__MOVE_SPEED, ARM_MOVE_TIME, ARM_MOVE_RADIUS);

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

bool ARMLebai::arm_target_reachable(const std::map<std::string, double>& pose)
{
  if (lebai_sdk_.get() == nullptr) {
    std::cerr << "ERROR: lebai sdk uninitialized" << std::endl;
    return false;
  }

  std::vector<double> joints_pose;
  lebai::l_master::KinematicsInverseResp kinematic_result;

  joints_pose = this->arm_get_joint_positions();
  kinematic_result = lebai_sdk_->kinematics_inverse(pose, joints_pose);

  std::cout << "DEBUG: lebai target reachable=" << kinematic_result.ok << std::endl;
  return kinematic_result.ok;
}

void ARMLebai::arm_release()
{
  if (lebai_sdk_.get() == nullptr) {
    std::cerr << "ERROR: lebai sdk uninitialized" << std::endl;
    return;
  }

  lebai_sdk_->stop_sys();

  std::cout << "DEBUG: lebai release done " << std::endl;
}

}  // namespace arm_manager
}  // namespace arm_service
