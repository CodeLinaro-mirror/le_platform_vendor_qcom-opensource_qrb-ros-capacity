/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef AMR_API_AMR_MANAGER_C_HPP_
#define AMR_API_AMR_MANAGER_C_HPP_

using namespace std;
using namespace amr_api;

#ifdef __cplusplus
extern "C" {
#endif

namespace amr_api_c
{
/**
   * @desc Initialize AMR, AMR controler starts working,
   * application can call to other interfaces
   * @return true or false
   */
  bool init_amr();

  /**
   * @desc Release AMR, AMR controler stops working,
   * application calls to other interfaces will fail
   * @return true or false
   */
  bool release_amr();

  /**
   * @desc Get map information
   * @param map Map data
   * @param len Buffer memory size
   * @return true or false
   */
  bool get_map(grid_map& map);

  /**
   * @desc Send command to AMR controller
   * @param cmd Reference to amr_api::Command
   * @param goal When command is FollowPath, it is follow path data,
   *             when command is P2PNav, it is target position,
   *             for others it is null.
   * @return CmdStatus
   */
  CmdStatus send_cmd(Command cmd, double* buf, int len);

  /**
   * @desc Send subcommand to AMR controller
   * @param cmd Reference to amr_api::SubCommand
   * @return CmdStatus
   */
  CmdStatus send_subcmd(SubCommand cmd);

  /**
   * @desc Register motion path callback to get pose of path
   * @param f Reference to amr_api::AMRCallbackBase
   */
  void register_amr_motion_path_cb(motion_pose_changed_func_t f);

  /**
   * @desc Register command completed callback function
   * @param f Reference to amr_api::AMRCallbackBase
   */
  void register_command_status_cb(command_status_completed_func_t f);

  /**
   * @desc Get the current pose of AMR
   * @param pose Reference to amr_api::amr_pose
   * @return true or false
   */
  bool get_amr_pose(amr_pose& pose);

  /**
   * @desc Register command completed
   * @param info Reference to amr_api::status_info
   * @return true or false
   */
  bool get_amr_status(status_info& info);

  /**
   * @desc Register AMR status changed callback function
   * @param f Reference to amr_api::AMRCallbackBase
   */
  void register_amr_status_cb(amr_status_changed_func_t f);

  /**
   * @desc Enable/disable developer mode
   * @param ture means eanble devloper mode
   */
  void set_developer_mode(bool eanble);

  bool me_completed();

  int8_t add_marked_narrow_area(narrow_area* area);

  int8_t add_marked_point(amr_pose* point);

  uint8_t get_marked_narrow_area_list(narrow_area* list);

  bool get_marked_point_list(uint32_t narrow_area_id, amr_pose* list);

  bool delete_marked_narrow_area(uint32_t narrow_area_id);

  bool delete_marked_point(amr_pose& point);

  uint32_t add_waypoint(amr_pose& point);
  bool remove_waypoint(uint32_t id);
  uint32_t get_waypoint_id_list(uint32_t* list);
  bool get_waypoint(uint32_t id, amr_pose& point);
  bool add_virtual_path(uint32_t waypoint_id, uint32_t* buf, uint32_t len);
  bool remove_virtual_path(uint32_t waypoint_id, uint32_t* buf, uint32_t len);
  uint32_t get_virtual_path(uint32_t waypoint_id, uint32_t* buf);
  uint32_t add_target_waypoint(amr_pose& point);
  bool record_compensated_position(uint32_t id);
  bool compensate_position(uint32_t id);

}//namespace amr_api_c
#ifdef __cplusplus
}
#endif
#endif  // AMR_API_AMR_MANAGER_C_HPP_
