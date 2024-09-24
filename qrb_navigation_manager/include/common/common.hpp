/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NAVIGATION_MANAGER_COMMON
#define NAVIGATION_MANAGER_COMMON

#include <string>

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
};

class StringUtil {
public:
  static std::string api_id_to_string(int id) {
    std::string message;
    switch ((APIID)id) {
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
} // namespace navigation_manager
} // namespace qrb

#endif