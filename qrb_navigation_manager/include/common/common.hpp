/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NAVIGATION_MANAGER_COMMON
#define NAVIGATION_MANAGER_COMMON

#include <string>
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_2d_msgs/msg/twist2_d.hpp"

#define COSTMAP_UNKNOWN -1
#define COSTMAP_FREE 0
#define COSTMAP_OBSTACLE 100

namespace qrb {
namespace navigation_manager {

// point in 2d map
typedef struct {
  double x;     // x coordinate of point
  double y;     // y coordinate of point
  double angle; // angle of point, unit: degree
} point_2d;

// point with waypoint info
typedef struct {
  uint32_t waypoint_id; // id is zero if current point is not a waypoint
  point_2d point;       // point in 2d map
} waypoint_2d;

enum class APIID {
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
  GetP2pPath = 13,
  GetFollowPath = 14,
  AddWaypoint = 15,
  RemoveWaypoint = 16,
  GetWaypointIDList = 17,
  GetWaypoint = 18,
  AddVirtualPath = 19,
  RemoveVirtualPath = 20,
  GetVirtualPath = 21,
  SetBypassing = 22,
  P2PNavigation = 23,
  QTIFollowPath = 24,
  FollowPath = 25,
  StartMapping = 26,
  StopMapping = 27,
  LoadMap = 28,
  RemoveWaypointAndVirtualPath = 29,
};

enum class Navigation_Type {
  P2P_ANGLE_ASTAR = 1, // global path from angle a star algorithm
  P2P = 2,             // global path from a star algorithm or follow path
  AE = 3,
  FOLLOW_PATH = 4,
  QTI_FOLLOW_PATH = 5,
};

enum class SubCommand
{
  CANCEL = 1,
  PAUSE = 2,
  RESUME = 3,
};

class StringUtil {
public:
  static std::string api_id_to_string(int id) {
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
    case APIID::GetP2pPath:
      message = "GetP2pPath";
      break;
    case APIID::GetFollowPath:
      message = "GetFollowPath";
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
	case APIID::SetBypassing:
      message = "SetBypassing";
      break;
	case APIID::P2PNavigation:
      message = "P2PNavigation";
      break;
	case APIID::QTIFollowPath:
      message = "QTIFollowPath";
      break;
	case APIID::FollowPath:
      message = "FollowPath";
      break;
	case APIID::StartMapping:
      message = "StartMapping";
      break;
	case APIID::StopMapping:
      message = "StopMapping";
      break;
	case APIID::LoadMap:
      message = "LoadMap";
      break;
	case APIID::RemoveWaypointAndVirtualPath:
      message = "RemoveWaypointAndVirtualPath";
      break;
    default:
      message = "INVAILD";
      break;
    }
    return message;
  }

  static std::string nav_type_to_string(int type) {
    std::string message;
    switch ((Navigation_Type)type) {
      case Navigation_Type::P2P_ANGLE_ASTAR:
        message = "P2P_ANGLE_ASTAR";
        break;
      case Navigation_Type::P2P:
        message = "P2P";
        break;
      case Navigation_Type::AE:
        message = "AE";
        break;
      case Navigation_Type::QTI_FOLLOW_PATH:
        message = "QTI_FOLLOW_PATH";
        break;
      case Navigation_Type::FOLLOW_PATH:
        message = "FOLLOW_PATH";
        break;
      default:
        message = "INVAILD";
        break;
    }
    return message;
  }

  static std::string subcmd_to_string(int cmd) {
    std::string message;
    switch((SubCommand)cmd) {
      case SubCommand::CANCEL:
        message = "CANCEL";
        break;
      case SubCommand::PAUSE:
        message = "PAUSE";
        break;
      case SubCommand::RESUME:
        message = "RESUME";
        break;
      default:
        message = "INVAILD";
        break;
    }
    return message;
  }
};

/**
 * @enum navigation_manager::BoolValue
 * @desc Enum class representing bool value.
 */
enum class BoolValue {
  FALSE = 0,
  TRUE = 1,
};

struct coordinate
{
  uint32_t x;
  uint32_t y;
};

typedef std::function<void(geometry_msgs::msg::Twist &velocity)>
    publish_twist_func_t;
typedef std::function<void(uint64_t request_id, bool result)>
    navigation_completed_func_t;
typedef std::function<void(nav_2d_msgs::msg::Twist2D &velocity)>
    get_robot_velocity_func_t;
typedef std::function<void(std::vector<point_2d> &path)>
    publish_real_path_func_t;
typedef std::function<void(std::vector<point_2d> &path, double x, double y)>
    publish_local_path_func_t;
typedef std::function<void(std::vector<point_2d> &path, double x, double y)>
    publish_global_path_func_t;
typedef std::function<void(point_2d &p)> get_current_point_func_t;
typedef std::function<void(geometry_msgs::msg::Twist& velocity, uint32_t duration)>
    publish_uninterruptable_twist_func_t;
} // namespace navigation_manager
} // namespace qrb

#endif