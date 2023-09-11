/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "amr_status_transporter.h"
#include "message.h"


namespace amr_controller
{
AMRStatusTransporter::AMRStatusTransporter(
  std::shared_ptr<LowPowerManager> & lowpower_manager)
: lowpower_manager_(lowpower_manager)
{
}

AMRStatusTransporter::~AMRStatusTransporter()
{
}

void AMRStatusTransporter::init_publisher()
{
}

void AMRStatusTransporter::init_subscription()
{
}

void AMRStatusTransporter::notify_exception_event(bool exception, int error_code)
{
}

void AMRStatusTransporter::send_amr_status(const amr_interfaces::msg::AMRStatus msg)
{
}

void AMRStatusTransporter::publish_amr_status()
{
}

void AMRStatusTransporter::wheel_status_callback(const amr_interfaces::msg::WheelStatus::SharedPtr msg)
{
}

void AMRStatusTransporter::battery_status_callback(const amr_interfaces::msg::BatteryInfo::SharedPtr msg)
{
}

void AMRStatusTransporter::update_map()
{
}

void AMRStatusTransporter::send_amr_state_changed(int state)
{
}

void AMRStatusTransporter::notify_chassis_work()
{
}

void AMRStatusTransporter::init_tf_subscriber()
{
}

void AMRStatusTransporter::convert_tf_to_pose()
{
}

void AMRStatusTransporter::update_amr_pose()
{
}

bool AMRStatusTransporter::is_pose_change()
{
  return true;
}

bool AMRStatusTransporter::is_equal(double a, double b)
{
  return false;
}
}