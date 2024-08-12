/*
 * Changes from Qualcomm Innovation Center are provided under the following license:
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef AMR_API_AMR_MANAGER_HPP_
#define AMR_API_AMR_MANAGER_HPP_

#include <mutex>
#include <map>
#include <condition_variable>
#include <pthread.h>
#include <thread>
#include <vector>
#include <gtk/gtk.h>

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
  AddMarkedNarrowAreaAndPoint = 13,
  GetMarkedNarrowAreaList = 14,
  GetMarkedPointList = 15,
  DeleteMarkedNarrowArea = 16,
  DeleteMarkedPoint = 17,
};

/**
 * @enum amr_api::StatusID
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
  DISABLE = 0, // disable value
  ENABLE = 1, // enable value
};

/**
 * @enum amr_api::ARMMode
 * @desc Enum class representing mode of arm.
 */
enum class ARMMode
{
  UNKNOWN = -1, // arm mode is unknown
  OFF = 0, // arm is shutdown mode
  CONTROL = 1, // arm is control mode
  TEACH = 2, // arm is teach mode
};

class StringUtil
{
public:
  static gchar* cmd_to_string(int cmd)
  {
    gchar* str;
    switch ((Command)cmd) {
      case Command::ME:
        str = g_strdup_printf("ME");
        break;
      case Command::AE:
        str = g_strdup_printf("AE");
        break;
      case Command::P2PNav:
        str = g_strdup_printf("P2PNav");
        break;
      case Command::FollowPath:
        str = g_strdup_printf("FollowPath");
        break;
      case Command::Charging:
        str = g_strdup_printf("Charging");
        break;
      default:
        str = g_strdup_printf("Invalid cmd");
        break;
    }
    return str;
  }

  static gchar* subcmd_to_string(int cmd)
  {
    gchar* str;
    switch ((SubCommand)cmd) {
      case SubCommand::Cancel:
        str = g_strdup_printf("Cancel");
        break;
      case SubCommand::Pause:
        str = g_strdup_printf("Pause");
        break;
      case SubCommand::Resume:
        str = g_strdup_printf("Resume");
        break;
      default:
        str = g_strdup_printf("Invalid subcmd");
        break;
    }
    return str;
  }

  static gchar* api_id_to_string(int id)
  {
    gchar* str;
    switch ((APIID)id) {
      case APIID::InitAMR:
        str = g_strdup_printf("InitAMR");
        break;
      case APIID::ReleaseAMR:
        str = g_strdup_printf("ReleaseAMR");
        break;
      case APIID::GetMap:
        str = g_strdup_printf("GetMap");
        break;
      case APIID::GetAMRPose:
        str = g_strdup_printf("GetAMRPose");
        break;
      case APIID::GetAMRStatus:
        str = g_strdup_printf("GetAMRStatus");
        break;
      case APIID::SendCmd:
        str = g_strdup_printf("SendCmd");
        break;
      case APIID::SendSubCmd:
        str = g_strdup_printf("SendSubCmd");
        break;
        case APIID::RegisterAMRMotionPathCB:
        str = g_strdup_printf("RegisterAMRMotionPathCB");
        break;
      case APIID::RegisterCommandStatusCB:
        str = g_strdup_printf("RegisterCommandStatusCB");
        break;
      case APIID::RegisterAMRStateCB:
        str = g_strdup_printf("RegisterAMRStateCB");
        break;
      case APIID::EnableDeveloperMode:
        str = g_strdup_printf("EnableDeveloperMode");
        break;
      case APIID::ME_Completed:
        str = g_strdup_printf("ME_Completed");
        break;
      default:
        str = g_strdup_printf("INVAILD");
        break;
    }
    return str;
  }

  static gchar* status_id_to_string(int id)
  {
    gchar* str;
    switch ((StatusID)id) {
      case StatusID::AMR_Exception:
        str = g_strdup_printf("AMR_Exception");
        break;
      case StatusID::Battery_Level:
        str = g_strdup_printf("Battery_Level");
        break;
      case StatusID::Map:
        str = g_strdup_printf("Map");
        break;
      case StatusID::Pose:
        str = g_strdup_printf("Pose");
        break;
      case StatusID::State_Machine:
        str = g_strdup_printf("State_Machine");
        break;
      case StatusID::Wheel:
        str = g_strdup_printf("Wheel");
        break;
      default:
        str = g_strdup_printf("Invalid status id");
        break;
    }
    return str;
  }

  static gchar* state_to_string(int id)
  {
    gchar* str;
    switch ((AMRState)id) {
      case AMRState::Inactive:
        str = g_strdup_printf("Inactive");
        break;
      case AMRState::Idle:
        str = g_strdup_printf("Idle");
        break;
      case AMRState::Ready:
        str = g_strdup_printf("Ready");
        break;
      case AMRState::ON_AE:
        str = g_strdup_printf("ON_AE");
        break;
      case AMRState::ON_P2PNav:
        str = g_strdup_printf("ON_P2PNav");
        break;
      case AMRState::P2PNav_Wait:
        str = g_strdup_printf("P2PNav_Wait");
        break;
      case AMRState::ON_FollowPath:
        str = g_strdup_printf("ON_FollowPath");
        break;
      case AMRState::FollowPath_Wait:
        str = g_strdup_printf("FollowPath_Wait");
        break;
      case AMRState::ON_Low_Power:
        str = g_strdup_printf("ON_Low_Power");
        break;
      case AMRState::Low_Power_Charging:
        str = g_strdup_printf("Low_Power_Charging");
        break;
      case AMRState::ON_Error:
        str = g_strdup_printf("ON_Error");
        break;
      case AMRState::ON_Low_Power_Error:
        str = g_strdup_printf("ON_Low_Power_Error");
        break;
      case AMRState::ON_ME:
        str = g_strdup_printf("ON_ME");
        break;
      case AMRState::ME_DONE:
        str = g_strdup_printf("ME_DONE");
        break;
      default:
        str = g_strdup_printf("Invalid state");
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
  double pose_point_x;            // x coordinate position of a point in 2d space
  double pose_point_y;            // y coordinate position of a point in 2d space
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
  int8_t* data;                  // The map data, in row-major order, starting with (0,0)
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

  bool me_completed();

  /**
   * @desc Get map information
   * @param map Map data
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
  CmdStatus send_cmd(Command cmd, double* goal, int len);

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
   * @desc Set the path that is used by follow path navigation
   * @param buf Path data
   * @param len Buffer memory size
   * @return 0 if set failed, index if set successfully
   */
  uint8_t set_path(void* path, uint32_t len);

  /**
   * @desc Get the instance of AMRManager
   * @return AMRManager signal instance
   */
  static AMRManager* get_instance();

  /**
   * @desc Enable/disable developer mode
   * @param ture means eanble devloper mode
   */
  void set_developer_mode(bool eanble);

  uint8_t add_marked_narrow_area(narrow_area* area);

  uint8_t add_marked_point(amr_pose* point);

  uint32_t get_marked_narrow_area_list(narrow_area* list);

  bool get_marked_point_list(uint32_t id, amr_pose* list);

  bool delete_marked_narrow_area(uint32_t id);

  bool delete_marked_point(amr_pose& point);

  bool change_mode(uint8_t mode);

  bool check_anchor_point();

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

  static AMRManager *m_AMRManager;
  int socket_client_fd_;
  std::mutex request_mutex_;
  uint64_t api_requst_id_ = 0;
  std::shared_ptr<std::thread> thread_;
  std::condition_variable cv_;
};
}
#endif  // AMR_API_AMR_MANAGER_HPP_
