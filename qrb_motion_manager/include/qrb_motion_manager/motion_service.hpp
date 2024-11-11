// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_MOTION_MANAGER__MOTION_SERVICE_HPP_
#define QRB_MOTION_MANAGER__MOTION_SERVICE_HPP_

#include <vector>

#include "qrb_motion_manager/common/common.hpp"
#include "qrb_motion_manager/common/config_manager.hpp"
#include "qrb_motion_manager/motion_manager/motion_manager.hpp"
#include "qrb_motion_manager/status_monitor/status_monitor.hpp"
#include "qrb_motion_manager/motion_machine/motion_machine.hpp"
#include "qrb_motion_manager/motion_planner/planner_controller.hpp"

namespace qrb
{
namespace motion_manager
{

class MotionService
{
public:
  static std::shared_ptr<MotionService> get_instance();

  ~MotionService();

  // ========================== register callback =======================================
  void register_velocity_callback(velocity_callback_func_t velocity_cb);

  void register_motion_status_callback(motion_status_callback_func_t status_cb);

  void register_motion_command_callback(motion_command_callabck_func_t command_cb);

  void register_path_callback(path_callback_func_t path_cb);

  // ============================ request motion =========================================
  int request_arc_motion(VELOCITY_LEVEL velocity, double radius, double angle);

  int request_circle_motion(VELOCITY_LEVEL velocity, double radius, int lap_num, bool direction);

  int request_line_motion(VELOCITY_LEVEL velocity, double distance);

  int request_rectangle_motion(VELOCITY_LEVEL velocity, double width, double height,
                               bool direction);

  int request_rotation_motion(VELOCITY_LEVEL velocity, double angle);

  bool request_stop_motion(int request_id);

  // update pose
  void update_pose(motion_pose pose);

  // ============================ update state =============================================
  void update_navigation_status(bool status);

  void update_low_power_status(bool status);

  void update_charging_status(bool status);

  void update_diagnostic_status(bool status);

private:
  MotionService();

  void init();

  std::shared_ptr<ConfigManager> config_manager_;
  std::shared_ptr<PlannerController> planner_;
  std::shared_ptr<MotionMachine> machine_;
  std::shared_ptr<MotionManager> motion_manager_;
  std::shared_ptr<StatusMonitor> status_monitor_;
};

}  // namespace motion_manager
}  // namespace qrb

#endif  // QRB_MOTION_MANAGER__MOTION_SERVICE_HPP_