/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

 #ifndef AMR_API_AMR_CALLBACK_BASE_HPP_
#define AMR_API_AMR_CALLBACK_BASE_HPP_

#include "amr_manager.hpp"


namespace amr_api
{
/**
 * @class amr_api::AMRCallbackBase
 * @desc The callback base class that application can extend it for geting navigation
 * data
 */
class AMRCallbackBase
{
public:
  /**
   * @desc A constructor for amr_api::AMRCallbackBase
   */
  explicit AMRCallbackBase();

  /**
   * @desc A destructor for amr_api::AMRCallbackBase class
   */
  ~AMRCallbackBase();

  /**
   * @desc Return pose of motion when ARM is moving
   * @param pose_x The x coordinate of AMR pose
   * @param pose_y The y coordinate of AMR pose
   * @param pose_z The z coordinate of AMR pose
   */
  static void motion_pose_changed(amr_pose pose);

  /**
   * @desc Represents the completion of command execution
   * @param cmd Reference to amr_api::Command
   * @param result The result of command execution, true means success
   */
  static void command_status_completed(Command cmd, bool result);

  /**
   * @desc Return status when AMR status is changed
   * @param info Reference to amr_api::StatusInfo
   */
  static void amr_status_changed(status_info info);
};
}// namespace amr_api
#endif  // AMR_API_AMR_CALLBACK_BASE_HPP_
