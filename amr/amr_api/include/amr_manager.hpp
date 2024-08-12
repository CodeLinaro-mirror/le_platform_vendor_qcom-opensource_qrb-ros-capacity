/*
 * Changes from Qualcomm Innovation Center are provided under the following license:
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef AMR_API_AMR_MANAGER_HPP_
#define AMR_API_AMR_MANAGER_HPP_

#include <mutex>
#include <string.h>
#include <map>
#include <condition_variable>
#include <pthread.h>
#include <thread>
#include <vector>

#define CLIENT_SOCKET_PATH "/tmp/client.sock"
#define SERVER_SOCKET_PATH "/tmp/server.sock"
#define SOCKET_MSG_SIZE_MAX 1024
#define SOCKET_MSG_BODY_SIZE_MAX 1000
#define SOCKET_MSG_SEPARATOR ":"
#define SOCKET_MSG_BODY_SEPARATOR ","
#define SOCKET_MSG_SEPARATOR_ID_INDEX 0;
#define SOCKET_MSG_SEPARATOR_LENGTH_INDEX 1;
#define SOCKET_MSG_SEPARATOR_BODY_INDEX 2;
#define API_TIMEOUT 1   // timeout for api call

using namespace std;

namespace amr_api
{
/**
 * @enum amr_api::Command
 * @desc Enum class representing the command of controlling AMR.
 */
enum class Command
{
  ME = 1, //user manual exploration to build map
  AE = 2, //AMR autonomous exploration to build map
  P2PNav = 3, //AMR navigates from one point location to another point location
  FollowPath = 4, //AMR navigates by path
  Charging = 5,   // AMR return charging station
};

/**
 * @enum amr_api::SubCommand
 * @desc Enum class representing the subcommand of controlling AMR.
 */
enum class SubCommand
{
  Cancel = 1, //Cancel the current command
  Pause = 2, //Pause the current command
  Resume = 3 //Continue to execute the current command if the command is paused
};

/**
 * @enum amr_api::CmdStatus
 * @desc Enum class representing the result of command or subcommand.
 */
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
 * @enum amr_api::APIID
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
  RegisterAMRStateCB = 10,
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
 * @enum amr_api::StatusID
 * @desc Enum class representing the changed status.
 */
enum class StatusID
{
  AMR_Exception = 1, //AMR happens an exception or restores to normal
  Battery_Level = 2, //Battery level of AMR is changed
  Map = 3, //New mapping
  Pose = 4, //Pose of AMR is changed
  State_Machine = 5, //State of AMR is changed
  Wheel = 6 //The linear or angular velocities of wheels is changed
};

/**
 * @enum amr_api::AMRState
 * @desc Enum class representing AMR state.
 */
enum class AMRState
{
  Inactive = 1, //AMR does not work
  Idle = 2, //AMR can work
  Ready = 3, //AMR can start to navigate
  ON_AE = 4, //AMR is mapping
  ON_FollowPath = 5, //AMR is navigating by follow path
  FollowPath_Wait = 6, //AMR pauses following path navigation
  ON_P2PNav = 7, //AMR is navigating by P2P
  P2PNav_Wait = 8, //AMR pauses navigation
  ON_Low_Power = 9,
  Low_Power_Charging = 10,
  ON_Error = 11, //AMR happens an exception
  ON_Low_Power_Error = 12,
  ON_ME = 13,
  ME_DONE = 14 //AMR is returning to the charging station
};

/**
 * @enum amr_api::ErrorCode
 * @desc Enum class representing causes of errors.
 */
enum class ErrorCode
{
  ERROR_UNABLE_MOVE = 1, //AMR cannot move
  ERROR_WHEEL = 2, //wheel of AMR has failed
};

/**
 * @enum amr_api::BoolValue
 * @desc Enum class representing bool value.
 */
enum class BoolValue
{
  FALSE = 0, // disable value
  TRUE = 1, // enable value
};

/**
 * @enum amr_api::ARMMode
 * @desc Enum class representing mode of arm.
 */
enum class ARMMode
{
  UNKNOWN = 0, // arm mode is unknown
  OFF = 1, // arm is shutdown mode
  CONTROL = 2, // arm is control mode
  TEACH = 3, // arm is teach mode
};

class StringUtil
{
public:
  static std::string cmd_status_to_string(uint8_t status)
  {
    std::string str;
    switch ((CmdStatus)status) {
      case CmdStatus::SUCCEEDED:
        str = "SUCCEEDED";
        break;
      case CmdStatus::FAILED:
        str = "FAILED";
        break;
      case CmdStatus::CMD_INVALID:
        str = "CMD_INVALID";
        break;
      case CmdStatus::STATE_INVALID:
        str = "STATE_INVALID";
        break;
      default:
        str = "Invalid status";
        break;
    }
    return str;
  }

  static std::string cmd_to_string(uint8_t cmd)
  {
    std::string str;
    switch ((Command)cmd) {
      case Command::ME:
        str = "ME";
        break;
      case Command::AE:
        str = "AE";
        break;
      case Command::P2PNav:
        str = "P2PNav";
        break;
      case Command::FollowPath:
        str = "FollowPath";
        break;
      case Command::Charging:
        str = "Charging";
        break;
      default:
        str = "Invalid cmd";
        break;
    }
    return str;
  }

  static std::string subcmd_to_string(uint8_t sub_cmd)
  {
    std::string str;
    switch ((SubCommand)sub_cmd) {
      case SubCommand::Cancel:
        str = "Cancel";
        break;
      case SubCommand::Pause:
        str = "Pause";
        break;
      case SubCommand::Resume:
        str = "Resume";
        break;
      default:
        str = "Invalid subcmd";
        break;
    }
    return str;
  }

  static std::string api_id_to_string(uint8_t id)
  {
    std::string str;
    switch ((APIID)id) {
      case APIID::InitAMR:
        str = "InitAMR";
        break;
      case APIID::ReleaseAMR:
        str = "ReleaseAMR";
        break;
      case APIID::GetMap:
        str = "GetMap";
        break;
      case APIID::GetAMRPose:
        str = "GetAMRPose";
        break;
      case APIID::GetAMRStatus:
        str = "GetAMRStatus";
        break;
      case APIID::SendCmd:
        str = "SendCmd";
        break;
      case APIID::SendSubCmd:
        str = "SendSubCmd";
        break;
        case APIID::RegisterAMRMotionPathCB:
        str = "RegisterAMRMotionPathCB";
        break;
      case APIID::RegisterCommandStatusCB:
        str = "RegisterCommandStatusCB";
        break;
      case APIID::RegisterAMRStateCB:
        str = "RegisterAMRStateCB";
        break;
      case APIID::EnableDeveloperMode:
        str = "EnableDeveloperMode";
        break;
      case APIID::ME_Completed:
        str = "ME_Completed";
        break;
      case APIID::AddMarkedNarrowArea:
        str = "AddMarkedNarrowArea";
        break;
      case APIID::AddMarkedPoint:
        str = "AddMarkedPoint";
        break;
      case APIID::GetMarkedNarrowAreaList:
        str = "GetMarkedNarrowAreaList";
        break;
      case APIID::GetMarkedPointList:
        str = "GetMarkedPointList";
        break;
      case APIID::DeleteMarkedNarrowArea:
        str = "DeleteMarkedNarrowArea";
        break;
      case APIID::DeleteMarkedPoint:
        str = "DeleteMarkedPoint";
        break;
      case APIID::ChangeMode:
        str = "ChangeMode";
        break;
      case APIID::AdjustAngle:
        str = "AdjustAngle";
        break;
      case APIID::AdjustLinearOdom:
        str = "AdjustLinearOdom";
        break;
      case APIID::CheckAnchorPoint:
        str = "CheckAnchorPoint";
        break;
      case APIID::AddWaypoint:
        str = "AddWaypoint";
        break;
      case APIID::RemoveWaypoint:
        str = "RemoveWaypoint";
        break;
      case APIID::GetWaypointIDList:
        str = "GetWaypointIDList";
        break;
      case APIID::GetWaypoint:
        str = "GetWaypoint";
        break;
      case APIID::AddVirtualPath:
        str = "AddVirtualPath";
        break;
      case APIID::RemoveVirtualPath:
        str = "RemoveVirtualPath";
        break;
      case APIID::GetVirtualPath:
        str = "GetVirtualPath";
        break;
      case APIID::AddTargetWaypoint:
        str = "AddTargetWaypoint";
        break;
      case APIID::RecordCompensatedPosition:
        str = "RecordCompensatedPosition";
        break;
      case APIID::RemoveCompensatedPosition:
        str = "RemoveCompensatedPosition";
        break;
      case APIID::GetCompensatedPositionList:
        str = "GetCompensatedPositionList";
        break;
      case APIID::CompensatePosition:
        str = "CompensatePosition";
        break;
      case APIID::GetARMMode:
        str = "GetARMMode";
        break;
      case APIID::SetARMMode:
        str = "SetARMMode";
        break;
      case APIID::MoveARMTcpPose:
        str = "MoveARMTcpPose";
        break;
      case APIID::GetARMTcpPose:
        str = "GetARMTcpPose";
        break;
      case APIID::ARMTargetReachable:
        str = "ARMTargetReachable";
        break;
      default:
        str = "INVAILD";
        break;
    }
    return str;
  }

  static std::string status_id_to_string(uint8_t id)
  {
    std::string str;
    switch ((StatusID)id) {
      case StatusID::AMR_Exception:
        str = "AMR_Exception";
        break;
      case StatusID::Battery_Level:
        str = "Battery_Level";
        break;
      case StatusID::Map:
        str = "Map";
        break;
      case StatusID::Pose:
        str = "Pose";
        break;
      case StatusID::State_Machine:
        str = "State_Machine";
        break;
      case StatusID::Wheel:
        str = "Wheel";
        break;
      default:
        str = "Invalid status id";
        break;
    }
    return str;
  }

  static std::string state_to_string(uint8_t state)
  {
    std::string str;
    switch ((AMRState)state) {
      case AMRState::Inactive:
        str = "Inactive";
        break;
      case AMRState::Idle:
        str = "Idle";
        break;
      case AMRState::Ready:
        str = "Ready";
        break;
      case AMRState::ON_AE:
        str = "ON_AE";
        break;
      case AMRState::ON_P2PNav:
        str = "ON_P2PNav";
        break;
      case AMRState::P2PNav_Wait:
        str = "P2PNav_Wait";
        break;
      case AMRState::ON_FollowPath:
        str = "ON_FollowPath";
        break;
      case AMRState::FollowPath_Wait:
        str = "FollowPath_Wait";
        break;
      case AMRState::ON_Low_Power:
        str = "ON_Low_Power";
        break;
      case AMRState::Low_Power_Charging:
        str = "Low_Power_Charging";
        break;
      case AMRState::ON_Error:
        str = "ON_Error";
        break;
      case AMRState::ON_Low_Power_Error:
        str = "ON_Low_Power_Error";
        break;
      case AMRState::ON_ME:
        str = "ON_ME";
        break;
      case AMRState::ME_DONE:
        str = "ME_DONE";
        break;
      default:
        str = "Invalid state";
        break;
    }
    return str;
  }
};

// Pose
typedef struct
{
  double x;  // The x coordinate of AMR pose in 2d map
  double y;  // The y coordinate of AMR pose
  double angle;  // The angle of AMR pose in 2d map
} amr_pose;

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

// Status information of AMR
typedef struct
{
  uint8_t status_id;              // Indicate which status is changed, Reference to amr_api::StatusID
  bool amr_exception;             // Indicate whether AMR is in an exception state
  uint8_t error_code;             // which error causes the exception, Reference to amr_api::ErrorCode
  double pose_point_x;            // x coordinate of a point in 2d space
  double pose_point_y;            // y coordinate of a point in 2d space
  double pose_point_z;            // angle of a point in 2d space
  uint8_t current_state;          // Current AMR state, Reference to amr_api::AMRState
  uint8_t battery_level;          // Current battery level of AMR
  double linear_vel_x;            // Linear velocity in x direction
  double linear_vel_y;            // Linear velocity in y direction
  double linear_vel_z;            // Linear velocity in z direction
  double linear_acc_x;            // Acceleration in x direction
  double linear_acc_y;            // Acceleration in y direction
  double linear_acc_z;            // Acceleration in z direction
  double angular_vel_x;           // Angular velocity in x direction
  double angular_vel_y;           // Angular velocity in y direction
  double angular_vel_z;           // Angular velocity in z direction
  double angular_acc_x;           // Angular acceleration in x direction
  double angular_acc_y;           // Angular acceleration in y direction
  double angular_acc_z;           // Angular acceleration in z direction
  float map_resolution;           // The map resolution
  uint32_t map_width;             // Map width
  uint32_t map_height;            // Map height
  double mileage;
} status_info;

// Grid map
typedef struct
{
  uint32_t width;                 // Map width
  uint32_t height;                // Map height
  float resolution;               // The map resolution
  int8_t* data;                   // The map data, in row-major order, starting with (0,0)
                                  // Occupancy probabilities are in the range [0,100]
                                  // Unknown is -1
} grid_map;

typedef void (*motion_pose_changed_func_t)(amr_pose pose);
typedef void (*command_status_completed_func_t)(Command cmd, CmdStatus result);
typedef void (*amr_state_changed_func_t)(status_info info);

/**
 * @class amr_api::AMRManager
 * @desc The AMRManager create an socket link to send requests to
 * control the AMR.
 */
class AMRManager
{
public:
  /**
   * @desc A constructor for AMRManager
   */
  AMRManager();

  /**
   * @desc A destructor for AMRManager
   */
  ~AMRManager();

  /**
   * @desc Get the instance of AMRManager
   * @return AMRManager signal instance
   */
  static AMRManager* get_instance();

  // Client-side interface to the AMR controller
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

  void save_map(grid_map& map);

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
   * @desc Register AMR state changed callback function
   * @param f Reference to amr_api::AMRCallbackBase
   */
  void register_amr_state_cb(amr_state_changed_func_t f);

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

  bool change_mode(uint8_t mode);

  bool adjust_angle(double angle);

  bool adjust_linear_odom(double odom);

  uint32_t add_waypoint(amr_pose& point);
  bool remove_waypoint(amr_pose& waypoint);
  bool remove_waypoint(uint32_t id);
  uint32_t get_waypoint_id_list(uint32_t* list);
  bool get_waypoint(uint32_t id, amr_pose& point);
  bool add_virtual_path(uint32_t waypoint_id, uint32_t* buf, uint32_t len);
  bool remove_virtual_path(uint32_t waypoint_id, uint32_t* buf, uint32_t len);
  uint32_t get_virtual_path(uint32_t waypoint_id, uint32_t* buf);
  uint32_t add_target_waypoint(amr_pose& point);
  bool record_compensated_position(uint32_t id);
  bool remove_compensated_position(uint32_t id);
  uint32_t get_compensated_position_list(uint32_t* list);
  bool compensate_position(uint32_t id);
  ARMMode get_arm_mode();
  bool set_arm_mode(ARMMode mode);
  bool move_arm_tcp_pose(double x, double y, double z, double rx, double ry, double rz);
  uint32_t get_arm_tcp_pose(double* pose);
  bool arm_target_reachable(double x, double y, double z, double rx, double ry, double rz);

private:

  AMRManager(const AMRManager &signal);

  const AMRManager &operator = (const AMRManager& signal);

  /**
   * @desc Initialize to create & bind & connect a local socket
   */
  bool init_socket();

  void release_socket();

  /**
   * @desc Send message to API daemon
   * @param buf message
   */
  void send_socket_msg(uint64_t id, char* buf);

  /**
   * @desc Receive message from API daemon
   */
  void receive_socket_msg();

  /**
   * @desc Wait until notify is executed
   * @param id Reference to amr_api::AMRManager::create_api_request_id
   */
  void wait(uint64_t id);

  /**
   * @desc notify
   * @param id Reference to amr_api::AMRManager::create_api_request_id
   */
  void notify(uint64_t id);

  /**
   * @desc Create an api request id
   * @return api request id
   */
  uint64_t create_api_request_id();

  /**
   * @desc Convert api id to api name string
   * @param api_id Reference to amr_api::APIID
   * @return string
   */
  string convert_api_id_to_string(uint64_t api_id);

  void send_msg(uint64_t api_request_id, string& msg_str);

  void call_void_api(uint64_t api_request_id, uint8_t api_id);

  void call_cmd_api(
        uint64_t api_request_id,
        uint8_t api_id,
        Command cmd,
        vector<amr_pose>& goal);

  void call_subcmd_api(
        uint64_t api_request_id,
        uint8_t api_id,
        SubCommand cmd);

  void call_amr_pose_api(uint64_t api_request_id, uint8_t api_id);

  void call_amr_status_api(uint64_t api_request_id, uint8_t api_id);

  void call_develop_mode_api(
        uint64_t api_request_id, uint8_t api_id, bool enable);

  void call_add_marked_narrow_area_api(
        uint64_t api_request_id,
        uint8_t api_id,
        narrow_area* area);

  void call_add_marked_point_api(
       uint64_t api_request_id,
       uint8_t api_id,
       amr_pose* point);

  void call_get_marked_narrow_area_id_list_api(
        uint64_t api_request_id, uint8_t api_id);

  void call_get_marked_point_list_api(
        uint64_t api_request_id, uint8_t api_id, uint32_t narrow_area_id);

  void call_delete_marked_narrow_area_api(
        uint64_t api_request_id, uint8_t api_id, uint32_t narrow_area_id);

  void call_delete_marked_point_api(
        uint64_t api_request_id, uint8_t api_id, amr_pose& point);

  void call_change_mode_api(
        uint64_t api_request_id, uint8_t api_id, uint8_t mode);

  void call_adjust_angle_api(
        uint64_t api_request_id, uint8_t api_id, double angle);

  void call_adjust_linear_odom_api(
        uint64_t api_request_id, uint8_t api_id, double odom);

  void call_add_waypoint_api(
        uint64_t api_request_id, uint8_t api_id, amr_pose& point);
  void call_remove_waypoint_api(
        uint64_t api_request_id, uint8_t api_id, uint32_t waypoint_id);
  void call_get_waypoint_id_list_api(
        uint64_t api_request_id, uint8_t api_id);
  void call_get_waypoint_api(
        uint64_t api_request_id, uint8_t api_id, uint32_t waypoint_id);
  void call_add_virtual_path_api(
        uint64_t api_request_id, uint8_t api_id, vector<uint32_t>& path);
  void call_remove_virtual_path_api(
        uint64_t api_request_id, uint8_t api_id, vector<uint32_t>& path);
  void call_get_virtual_path_api(
        uint64_t api_request_id, uint8_t api_id, uint32_t waypoint_id);
  void call_record_compensated_position_api(
        uint64_t api_request_id, uint8_t api_id, uint32_t id);
  void call_remove_compensated_position_api(
        uint64_t api_request_id, uint8_t api_id, uint32_t id);
  void call_get_compensated_position_list_api(
        uint64_t api_request_id, uint8_t api_id);
  void call_compensate_position_api(
        uint64_t api_request_id, uint8_t api_id, uint32_t id);
  void call_set_arm_mode_api(
        uint64_t api_request_id,
        uint8_t api_id,
        uint8_t mode);
  void call_arm_tcp_pose_api(
        uint64_t api_request_id,
        uint8_t api_id,
        double x, double y, double z, double rx, double ry, double rz);

  bool get_string_return_value(uint64_t request_id, string& buf);

  /**
   * @desc Convert message to API id
   * @param buf message
   */
  void parse_socket_msg_to_api(uint64_t api_request_id, string msg);

  uint8_t parse_api_id(string msg);

  bool parse_api_return_value(string& msg, string& val);

  string parse_first_sub_string(
          string& str, size_t start_index, size_t& next_start_index);

  bool set_amr_status_info(string& str, status_info& info);

  bool set_command_status(string& api_return_value, Command& cmd, CmdStatus& result);

  bool set_amr_pose(string& api_return_value, amr_pose& pose);

  bool set_map(string& str, grid_map& map);

  bool set_amr_state_changed_info(string& str, status_info& info);

  bool set_narrow_area_list(string& str, narrow_area* list, uint8_t& count);

  bool set_marked_point_list(string& str, amr_pose* list);

  bool set_waypoint_id_list(string& str, uint32_t* list, uint32_t& count);
  bool set_waypoint(string& str, amr_pose& point);
  bool set_virtual_path(string& str, uint32_t* buf, uint32_t& count);
  bool set_arm_tcp_pose(string& str, double* pose, uint32_t& size);

  bool set_compensated_position_list(string& str, uint32_t* list, uint32_t& count);

  void convert_str_to_status_info(string& str, uint8_t index, status_info& info);

  bool convert_str_to_vector(string& str, vector<double>& info);

  bool convert_str_to_integer(string& str, int8_t& val);

  bool convert_str_to_integer32(string& str, uint32_t& val);

  bool confirm_separator(string& str, size_t start_index);

  void init_socket_daemon();
  void reinitialize_socket();
  void wait();
  void notify_socket_reinitialize();
  void print_api_duration(uint8_t api_id, chrono::steady_clock::time_point start);
  bool is_waypoint_invalid(amr_pose& point);
  bool get_map_info(grid_map& map);

  static AMRManager* m_AMRManager;
  int socket_client_fd_;
  std::mutex request_mutex_;
  uint64_t api_requst_id_ = 1;
  uint64_t api_wait_id_;
  std::shared_ptr<std::thread> thread_;

  std::mutex socket_mtx_;
  std::condition_variable cv_;
  bool socket_ready_ = false;

  std::mutex mtx_;
  std::condition_variable socket_cv_;
  std::shared_ptr<std::thread> daemon_thread_;
  bool socket_disconnection_;

};

}
#endif  // AMR_API_AMR_MANAGER_HPP_
