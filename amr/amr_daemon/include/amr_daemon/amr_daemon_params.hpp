/*
 * Changes from Qualcomm Innovation Center are provided under the following license:
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef AMR_DAEMON_AMR_DAEMON_PARAMS_HPP_
#define AMR_DAEMON_AMR_DAEMON_PARAMS_HPP_

#include "geometry_msgs/msg/pose_stamped.hpp"

#include "nav_msgs/msg/path.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "geometry_msgs/msg/vector3.hpp"
#include "amr_interfaces/msg/amr_status.hpp"

namespace amr_daemon
{
/**
 * @enum amr_daemon::Command
 * @desc Enum class representing the command of controlling AMR.
 */
enum class Command
{
  ME = 1, //User manual exploration to build map
  AE = 2, //AMR autonomous exploration to build map
  P2PNav = 3, //AMR navigates from one point location to another point location
  FollowPath = 4, //AMR navigates by path
  Charging = 5,   // AMR return charging station
};

/**
 * @enum amr_daemon::SubCommand
 * @desc Enum class representing the subcommand of controlling AMR.
 */
enum class SubCommand
{
  Cancel = 1, //Cancel the current command
  Pause = 2, //Pause the current command
  Resume = 3 //Continue to execute the current command if the command is paused
};

enum class CmdStatus
{
  SUCCEEDED = 0, //Command execution succeeded
  FAILED = 1, //Command execution failed, unknown failure reason
  CMD_INVALID = 2, //Command execution failed, command is invalid
  STATE_INVALID = 3 //Command execution failed, ignore command for current state
};

enum class ApiResult
{
  FAIL = 0, //Command execution failed
  SUCCESS = 1, //Command execution success
};

/**
 * @enum amr_daemon::APIID
 * @desc Enum class representing API name.
 */
enum class APIID
{
  InitAMR = 1,
  ReleaseAMR = 2,
  GetMap = 3,
  GetAMRPose = 4,
  GetAMRStatus = 5,
  SendCmd = 6,
  SendSubCmd = 7,
  RegisterAMRMotionPathCB = 8,
  RegisterCommandStatusCB = 9,
  RegisterAMRStatusCB = 10,
  EnableDeveloperMode = 11,
  ME_Completed = 12,
  AddMarkedNarrowArea = 13,
  AddMarkedPoint = 14,
  GetMarkedNarrowAreaList = 15,
  GetMarkedPointList = 16,
  DeleteMarkedNarrowArea = 17,
  DeleteMarkedPoint = 18,
  ChangeMode = 19,
  AdjustAngle = 20,
  AdjustLinearOdom = 21,
  CheckAnchorPoint = 22,
  AddWaypoint = 23,
  RemoveWaypoint = 24,
  GetWaypointIDList = 25,
  GetWaypoint = 26,
  AddVirtualPath = 27,
  RemoveVirtualPath = 28,
  GetVirtualPath = 29,
  AddTargetWaypoint = 30,
  RecordCompensatedPosition = 31,
  RemoveCompensatedPosition = 32,
  GetCompensatedPositionList = 33,
  CompensatePosition = 34,
  GetARMMode = 35,
  SetARMMode = 36,
  MoveARMTcpPose = 37,
  GetARMTcpPose = 38,
  ARMTargetReachable = 39,
};

/**
 * @enum amr_daemon::StatusID
 * @desc Enum class representing the changed status.
 */
enum class StatusID
{
  ALL = 0, //all items need be updated
  AMR_Exception = 1, //AMR happens an exception or restores to normal
  Battery_Level = 2, //Battery level of AMR is changed
  Map = 3, //New mapping
  Pose = 4, //Pose of AMR is changed
  State_Machine = 5, //State of AMR is changed
  Wheel = 6 //The linear or angular velocities of wheels is changed
};

/**
 * @enum amr_daemon::BoolValue
 * @desc Enum class representing bool type.
 */
enum class BoolValue
{
  False = 0,
  True = 1
};

// Pose
typedef struct
{
  double x;      // The x coordinate of point in 2d map
  double y;      // The y coordinate of point in 2d map
  double angle;  // The angle of point in 2d map
} point_2d;

// narrow area
typedef struct
{
  uint32_t id;// The id of narrow area, it is invalid when adding marked narrow area
  double x1;  // The x1 coordinate of narrow area in 2d map
  double y1;  // The y1 coordinate of narrow area in 2d map
  double x2;  // The x2 coordinate of narrow area in 2d map
  double y2;  // The y2 coordinate of narrow area in 2d map
  double x3;  // The x3 coordinate of narrow area in 2d map
  double y3;  // The y3 coordinate of narrow area in 2d map
  double x4;  // The x4 coordinate of narrow area in 2d map
  double y4;  // The y4 coordinate of narrow area in 2d map
} narrow_area;

class StringUtil
{
public:
  static std::string cmd_to_string(int cmd)
  {
    std::string message;
    switch ((Command)cmd) {
      case Command::ME:
        message = "ME";
        break;
      case Command::AE:
        message = "AE";
        break;
      case Command::P2PNav:
        message = "P2PNav";
        break;
      case Command::FollowPath:
        message = "FollowPath";
        break;
      case Command::Charging:
        message = "Charging";
        break;
      default:
        message = "Invalid cmd";
        break;
    }
    return message;
  }

  static std::string subcmd_to_string(int cmd)
  {
    std::string message;
    switch ((SubCommand)cmd) {
      case SubCommand::Cancel:
        message = "Cancel";
        break;
      case SubCommand::Pause:
        message = "Pause";
        break;
      case SubCommand::Resume:
        message = "Resume";
        break;
      default:
        message = "Invalid subcmd";
        break;
    }
    return message;
  }

  static std::string api_id_to_string(int id)
  {
    std::string message;
    switch ((APIID)id) {
      case APIID::InitAMR:
        message = "InitAMR";
        break;
      case APIID::ReleaseAMR:
        message = "ReleaseAMR";
        break;
      case APIID::GetMap:
        message = "GetMap";
        break;
      case APIID::GetAMRPose:
        message = "GetAMRPose";
        break;
      case APIID::GetAMRStatus:
        message = "GetAMRStatus";
        break;
      case APIID::SendCmd:
        message = "SendCmd";
        break;
      case APIID::SendSubCmd:
        message = "SendSubCmd";
        break;
        case APIID::RegisterAMRMotionPathCB:
        message = "RegisterAMRMotionPathCB";
        break;
      case APIID::RegisterCommandStatusCB:
        message = "RegisterCommandStatusCB";
        break;
      case APIID::RegisterAMRStatusCB:
        message = "RegisterAMRStatusCB";
        break;
      case APIID::EnableDeveloperMode:
        message = "EnableDeveloperMode";
        break;
      case APIID::ME_Completed:
        message = "ME_Completed";
        break;
      case APIID::AddMarkedNarrowArea:
        message = "AddMarkedNarrowArea";
        break;
      case APIID::AddMarkedPoint:
        message = "AddMarkedPoint";
        break;
      case APIID::GetMarkedNarrowAreaList:
        message = "GetMarkedNarrowAreaList";
        break;
      case APIID::GetMarkedPointList:
        message = "GetMarkedPointList";
        break;
      case APIID::DeleteMarkedNarrowArea:
        message = "DeleteMarkedNarrowArea";
        break;
      case APIID::DeleteMarkedPoint:
        message = "DeleteMarkedPoint";
        break;
      case APIID::ChangeMode:
        message = "ChangeMode";
        break;
      case APIID::AdjustAngle:
        message = "AdjustAngle";
        break;
      case APIID::AdjustLinearOdom:
        message = "AdjustLinearOdom";
        break;
      case APIID::CheckAnchorPoint:
        message = "CheckAnchorPoint";
        break;
      case APIID::AddWaypoint:
        message = "AddWaypoint";
        break;
      case APIID::RemoveWaypoint:
        message = "RemoveWaypoint";
        break;
      case APIID::GetWaypointIDList:
        message = "GetWaypointIDList";
        break;
      case APIID::GetWaypoint:
        message = "GetWaypoint";
        break;
      case APIID::AddVirtualPath:
        message = "AddVirtualPath";
        break;
      case APIID::RemoveVirtualPath:
        message = "RemoveVirtualPath";
        break;
      case APIID::GetVirtualPath:
        message = "GetVirtualPath";
        break;
      case APIID::AddTargetWaypoint:
        message = "AddTargetWaypoint";
        break;
      case APIID::RecordCompensatedPosition:
        message = "RecordCompensatedPosition";
        break;
      case APIID::RemoveCompensatedPosition:
        message = "RemoveCompensatedPosition";
        break;
      case APIID::GetCompensatedPositionList:
        message = "GetCompensatedPositionList";
        break;
      case APIID::CompensatePosition:
        message = "CompensatePosition";
        break;
      case APIID::GetARMMode:
        message = "GetARMMode";
        break;
      case APIID::SetARMMode:
        message = "SetARMMode";
        break;
      case APIID::MoveARMTcpPose:
        message = "MoveARMTcpPose";
        break;
      case APIID::GetARMTcpPose:
        message = "GetARMTcpPose";
        break;
      case APIID::ARMTargetReachable:
        message = "ARMTargetReachable";
        break;
      default:
        message = "INVAILD";
        break;
    }
    return message;
  }

  static std::string status_id_to_string(int id)
  {
    std::string message;
    switch ((StatusID)id) {
      case StatusID::AMR_Exception:
        message = "AMR_Exception";
        break;
      case StatusID::Battery_Level:
        message = "Battery_Level";
        break;
      case StatusID::Map:
        message = "Map";
        break;
      case StatusID::Pose:
        message = "Pose";
        break;
      case StatusID::State_Machine:
        message = "State_Machine";
        break;
      case StatusID::Wheel:
        message = "Wheel";
        break;
      case StatusID::ALL:
        message = "All";
        break;
      default:
        message = "Invalid status id";
        break;
    }
    return message;
  }
};

// CALLBACK
// =============================================================================================
typedef std::function<void(const geometry_msgs::msg::PoseStamped & pose)> motion_pose_changed_func_t;
typedef std::function<void(uint64_t request_id, uint8_t cmd_id, bool result)> command_status_completed_func_t;
typedef std::function<void(const amr_interfaces::msg::AMRStatus & msg)> amr_status_changed_func_t;
}


#endif  // AMR_DAEMON_AMR_DAEMON_PARAMS_HPP_