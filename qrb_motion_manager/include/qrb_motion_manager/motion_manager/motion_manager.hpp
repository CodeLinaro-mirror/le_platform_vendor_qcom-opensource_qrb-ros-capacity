// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_MOTION_MANAGER__MOTION_MANAGER_HPP_
#define QRB_MOTION_MANAGER__MOTION_MANAGER_HPP_

#include <vector>

#include "qrb_motion_manager/common/common.hpp"
#include "qrb_motion_manager/common/config_manager.hpp"
#include "qrb_motion_manager/motion_machine/motion_machine.hpp"
#include "qrb_motion_manager/motion_planner/planner_controller.hpp"
#include "qrb_motion_manager/status_monitor/status_monitor.hpp"

namespace qrb
{
namespace motion_manager
{

class MotionManager
{
public:
  MotionManager(std::shared_ptr<MotionMachine> machine,
                std::shared_ptr<PlannerController> planner,
                std::shared_ptr<StatusMonitor> status_monitor,
                std::shared_ptr<ConfigManager> config_manager);

  ~MotionManager();

  void update_pose(motion_pose pose);

  // ========================== register callback ===============================
  void register_velocity_callback(velocity_callback_func_t velocity_cb);

  void register_motion_status_callback(motion_status_callback_func_t status_cb);

  void register_motion_command_callback(motion_command_callabck_func_t command_cb);

  void register_path_callback(path_callback_func_t path_cb);

  // ========================== request motion ===================================
  int request_arc_motion(VELOCITY_LEVEL velocity, double radius, double angle);

  int request_circle_motion(VELOCITY_LEVEL velocity, double radius, int lap_num, bool direction);

  int request_line_motion(VELOCITY_LEVEL velocity, double distance);

  int request_rectangle_motion(VELOCITY_LEVEL velocity, double width, double height,
                               bool direction);

  int request_rotation_motion(VELOCITY_LEVEL velocity, double angle);

  bool request_stop_motion(int request_id);


private:
  int generate_request_id();

  void notify_motion_velocity(motion_velocity velocity);

  void notify_motion_status(bool on_motion);

  void notify_command_status(int request_id, MOTION_TYPE type, COMMAND_STATUS status);

  void receive_state_change(MACHINE_STATE old_state, MACHINE_STATE current_state);

  void send_machine_command(int request_id, std::shared_ptr<MotionInfo> motion);


  std::vector<velocity_callback_func_t> motion_velocity_cb_;
  std::vector<motion_status_callback_func_t> motion_status_cb_;
  std::vector<motion_command_callabck_func_t> motion_command_cb_;

  int request_count_ = 0;
  int current_request_id = 0;
  bool on_motion_ = false;

  std::shared_ptr<MotionMachine> machine_;
  std::shared_ptr<PlannerController> planner_;
  std::shared_ptr<StatusMonitor> status_monitor_;
  std::shared_ptr<ConfigManager> config_manager_;
};

}  // namespace motion_manager
}  // namespace qrb

#endif  // QRB_MOTION_MANAGER__MOTION_MANAGER_HPP_