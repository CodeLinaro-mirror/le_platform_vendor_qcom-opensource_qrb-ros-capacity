/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef AMR_CONTROLLER_AMR_STATE_MACHINE
#define AMR_CONTROLLER_AMR_STATE_MACHINE

#include "auto_mapper_action_client.h"
#include "navigator_action_client.h"
#include "amr_status_transporter.h"
#include "cartographer_service_client.h"
#include "amr_mode_service_client.h"
#include <thread>
#include <message_queue.h>
#include <vector>
#include <mutex>
#include <condition_variable>
#include <memory>
#include <string>

namespace amr_controller
{

class AutoMapperActionClient;
class NavigatorActionClient;
class AMRStatusTransporter;
class CartographerServiceClient;

class AMRStateMachine
{
private:
  std::mutex *mtx_;
  std::condition_variable *cv_;
  bool *sub_cmd_success_;
  void* path_buffer_;
  size_t path_len_;
  bool has_potential_cmd_;
  bool send_mapper_cmd_;
  bool send_navigator_cmd_;
  bool has_map_;
  int current_state_;
  bool running_;

  std::shared_ptr<AutoMapperActionClient> auto_mapper_client_;
  std::shared_ptr<NavigatorActionClient> navigator_client_;
  std::shared_ptr<AMRStatusTransporter> amr_status_transporter_;
  std::shared_ptr<CartographerServiceClient> cartographer_client_;
  std::shared_ptr<AMRModeServiceClient> amr_mode_client_;

  MessageQueue queue_;
  std::shared_ptr<std::thread> thread_handle_msg_;
  rclcpp::Logger logger_{ rclcpp::get_logger("amr_state_machine") };

  void enter_idle_state();
  void enter_ready_state();
  void enter_on_ae_state();
  void enter_on_me_state();
  void enter_me_done_state();
  void enter_on_p2p_state(const Message& msg);
  void enter_on_follow_path_state(const Message& msg);
  void enter_on_error_state();
  void enter_p2p_wait_state();
  void enter_follow_path_wait_state();
  void enter_on_low_power_error_state();
  void enter_on_low_power_state();

  void* get_current_path();
  void return_charging_station();

  bool update_state(const Message& msg);
  void handle_msg();
  void handle_failed(const Message& msg);
  void sub_cmd_callback(bool sub_cmd_success);

  void launch_cartographer_and_clear_map();
  void destroy_cartographer_and_save_map();
  void reset_odometer();
  void switch_rc_mode();
  void switch_navigation_mode();
  void send_me_finish_message();
  void notify_state_machine_changed();

public:

  const static int IN_ACTIVE = 1;
  const static int IDLE = 2;
  const static int READY = 3;
  const static int ON_AE = 4;
  const static int ON_FOLLOW_PATH = 5;
  const static int FOLLOW_PATH_WAIT = 6;
  const static int ON_P2PNAV = 7;
  const static int P2PNAV_WAIT = 8;
  const static int ON_LOW_POWER = 9;
  const static int LOW_POWER_CHARGING = 10;
  const static int ON_ERROR = 11;
  const static int ON_LOW_POWER_ERROR = 12;
  const static int ON_ME = 13;
  const static int ME_DONE = 14;

  void set_nav_client(std::shared_ptr<NavigatorActionClient>& nav_client);
  void set_auto_mapper_client(std::shared_ptr<AutoMapperActionClient>& auto_mapper_client);
  void set_status_transporter(std::shared_ptr<AMRStatusTransporter>& status_transporter);
  void set_cartographer_client(std::shared_ptr<CartographerServiceClient>& car_client);
  void set_amr_mode_client(std::shared_ptr<AMRModeServiceClient>& amr_mode_client);

  std::string get_current_state();
  void process_cmd(int cmd, void* buffer = nullptr, size_t len = -1);
  void process_sub_cmd(int cmd);
  void process_event(int event, int error_code = -1);

  void init_amr();
  void release_amr();
  void me_completed();
  bool check_potential_state(int cmd);

  AMRStateMachine(std::mutex & mtx, std::condition_variable & cv, bool & success);
  ~AMRStateMachine();

  std::string state_to_string(int msg)
  {
    std::string message;
    switch(msg) {
      case IN_ACTIVE:
        message = "IN_ACTIVE";
        break;
      case IDLE:
        message = "IDLE";
        break;
      case READY:
        message = "READY";
        break;
      case ON_AE:
        message = "ON_AE";
        break;
      case ON_ME:
        message = "ON_ME";
        break;
      case ME_DONE:
        message = "ME_DONE";
        break;
      case ON_FOLLOW_PATH:
        message = "ON_FOLLOW_PATH";
        break;
      case FOLLOW_PATH_WAIT:
        message = "FOLLOW_PATH_WAIT";
        break;
      case ON_P2PNAV:
        message = "ON_P2PNAV";
        break;
      case P2PNAV_WAIT:
        message = "P2PNAV_WAIT";
        break;
      case ON_LOW_POWER:
        message = "ON_LOW_POWER";
        break;
      case LOW_POWER_CHARGING:
        message = "LOW_POWER_CHARGING";
        break;
      case ON_ERROR:
        message = "ON_ERROR";
        break;
      case ON_LOW_POWER_ERROR:
        message = "ON_LOW_POWER_ERROR";
        break;
    }
    return message;
  }

};

}

#endif