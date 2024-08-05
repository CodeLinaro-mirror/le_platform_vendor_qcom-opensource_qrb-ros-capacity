/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include <cmath>
#include <memory>
#include <iostream>
#include <rclcpp/rclcpp.hpp>
#include "../include/narrow_controller/pid_controller.hpp"

namespace qrb
{
namespace navigation_manager
{

PidController::PidController()
{
  pid_v_ = std::make_shared<pidLinear>(0.15, 0.15, 0.0);
  pid_w_ = std::make_shared<pidAngular>(0.06, 0.03, 0.00);
  //  pid_w_ = std::make_shared<pidAngular>(0.25,0.03,0.0);
}

PidController::~PidController() {}

void PidController::reset_controller_flag()
{
  path_last_id_ = -1;
  path_target_id_ = -1;

  pid_v_->clearParam();
  pid_w_->clearParam();
  send_event(ControlEvent::RESET_CONTROLLER_EVENT);
}

void PidController::request_pid_control(const std::vector<Eigen::Vector2d>& planner_path)
{
  narrow_path_points_ = planner_path;
  //  write_path_to_file(narrow_path_points_);
  //  path_flag_ = true;
  send_event(ControlEvent::REQUEST_PID_CONTROL_EVENT);
}

void PidController::update_state(const Eigen::Vector3d Ps, const Eigen::Vector2d V_W)
{
  state_.x = Ps.x();
  state_.y = Ps.y();
  state_.yaw = Ps.z();
  state_.v = V_W.x();
  state_.w = V_W.y();
  //  write_states_to_file(state_);
  RCLCPP_INFO_STREAM(rclcpp::get_logger("pid_controller"),
                     "Ps. :  " << Ps.x() << ", " << Ps.y() << ", " << Ps.z());

  send_event(ControlEvent::START_RUN_EVENT);
  double rad_deviation = this->calculate_angle_deviation();
  // 0.52 rad qual to 30 degree
  if (abs(rad_deviation) > 0.52) {
    send_event(ControlEvent::ANGLE_DEVIATION_EVENT);
  } else if (abs(rad_deviation) < 0.2)  // 11 degree
  {
    send_event(ControlEvent::CONSISTENT_ANGLE_EVENT);
  }

  if (two_point_distance(Eigen::Vector2d{ state_.x, state_.y },
                         Eigen::Vector2d{ narrow_path_points_[path_last_id_][0],
                                          narrow_path_points_[path_last_id_][1] }) <
      stabilizing_distance_) {
    RCLCPP_INFO(rclcpp::get_logger("pid_controller"), "TEST");
    // RCLCPP_INFO_STREAM(rclcpp::get_logger("pid_controller") << " achieve stabilizing_distance_
    // !!! ");
    send_event(ControlEvent::APPROACH_DISTANCE_EVENT);
  }

  if (path_target_id_ >= 0 && path_last_id_ == path_target_id_ &&
      curr_ctrl_state_machine_ == CtrlStateMachine::distance_stabilization) {
    // this->calculate_anchor_point();
    Eigen::Vector2d robot_dir;
    Eigen::Vector2d goal_dir;
    robot_dir << cos(state_.yaw), sin(state_.yaw);
    // final direction is the path direction
    goal_dir << narrow_path_points_[path_target_id_][0] -
                    narrow_path_points_[path_target_id_ - 1][0],
        narrow_path_points_[path_target_id_][1] - narrow_path_points_[path_target_id_ - 1][1];

    double alpha;
    double angleCarToGoal;
    alpha = get_angle(robot_dir, goal_dir);
    angleCarToGoal = abs(alpha * 180 / M_PI);

    if (angleCarToGoal < stabilizing_angle_) {
      send_event(ControlEvent::APPROACH_ANGLE_EVENT);
    }
  }
}

void PidController::run(double& out_v, double& out_w)
{
  switch (curr_ctrl_state_machine_) {
    case CtrlStateMachine::idle:
      set_zero_speed();
      break;

    case CtrlStateMachine::path_ready:
      set_zero_speed();
      break;

    case CtrlStateMachine::start_tracking:
      enter_start_tracking();
      break;

    case CtrlStateMachine::tracking_trajectory:
      enter_tracking_trajectory();
      break;

    case CtrlStateMachine::angle_correction:
      enter_angle_correction();
      break;

    case CtrlStateMachine::distance_stabilization:
      enter_distance_stabilization();
      break;

    case CtrlStateMachine::target_stabilization:
      set_zero_speed();
      break;

    default:
      RCLCPP_INFO_STREAM(rclcpp::get_logger("pid_controller"), "pid_controller: "
                                                                   << "CtrlStateMachine Error");
      break;
  }

  set_speed(out_v, cmd_v_);
  set_speed(out_w, cmd_w_);
  constrain_speed(cmd_v_, cmd_w_);
}

int PidController::calculate_target_index()
{
  int target_index = -1;
  // 1.Calculate the index of the point closest to the current position of the car in the path point
  double d_min_val = std::numeric_limits<double>::infinity();
  for (int i = 0; i < narrow_path_points_.size(); ++i) {
    double d_val = sqrt(pow(state_.x - narrow_path_points_[i][0], 2) +
                        pow(state_.y - narrow_path_points_[i][1], 2));
    if (d_val < d_min_val) {
      d_min_val = d_val;
      target_index = i;
    }
  }
  // 2.Calculate the preview distance Lf
  double Lf = lf_Kp_ * state_.v + lf_min_dis_;
  // 3.Calculate the index of the index of the point closest to the preview distance in the path
  // point
  double L = 0.0;
  while (L <= Lf && (target_index + 1) < narrow_path_points_.size()) {
    L = sqrt(pow(state_.x - narrow_path_points_[target_index][0], 2) +
             pow(state_.y - narrow_path_points_[target_index][1], 2));
    target_index += 1;
  }
  // 4.Return target index
  return target_index;
}

double PidController::calculate_linear_speed(double target, double curr_v)
{
  double linear_v_delta = pid_v_->executePID(target, curr_v);
  return curr_v + linear_v_delta;
}

double PidController::calculate_angular_speed(double target_w, double curr_w)
{
  return pid_w_->executePID(target_w, curr_w);
}

double PidController::get_angle(Eigen::Vector2d angle1, Eigen::Vector2d angle2)
{
  // Calculate the angle of angle 1 relative to angle 2, counterclockwise is positive
  angle1.normalize();  // normalization
  angle2.normalize();  // normalization
  double crossProduct = angle1.x() * angle2.y() - angle1.y() * angle2.x();
  return atan2(crossProduct, angle1.dot(angle2));
}

double PidController::two_point_distance(const Eigen::Vector2d point_1,
                                         const Eigen::Vector2d point_2)
{
  return (point_1 - point_2).norm();
}

void PidController::set_speed(double& vel, double v)
{
  vel = v;
}

void PidController::constrain_speed(double& velocity, double& angular)
{
  if (velocity < cmd_v_min_) {
    velocity = cmd_v_min_;
  }
  if (velocity > cmd_v_max_) {
    velocity = cmd_v_max_;
  }
  if (fabs(angular) > cmd_w_max_) {  // Protection against excessive angular velocity
    angular = (angular > 0) ? cmd_w_max_ : -cmd_w_max_;
  }
  //  if (angular < -cmd_w_max_) { angular = -cmd_w_max_; }
  //  if (angular > cmd_w_max_) { angular = cmd_w_max_; }
}

void PidController::set_zero_speed()
{
  this->cmd_v_ = 0.0;
  this->cmd_w_ = 0.0;
}

bool PidController::is_path_finished()
{
  if (curr_ctrl_state_machine_ == CtrlStateMachine::target_stabilization) {
    return true;
  }
  return false;
}

void PidController::send_event(int event)
{
  update_controller_state_machine(event);
}

void PidController::update_controller_state_machine(int event)
{
  switch (event) {
    case ControlEvent::REQUEST_PID_CONTROL_EVENT:
      if (curr_ctrl_state_machine_ == CtrlStateMachine::idle) {
        curr_ctrl_state_machine_ = CtrlStateMachine::path_ready;
      }
      break;

    case ControlEvent::START_RUN_EVENT:
      if (curr_ctrl_state_machine_ == CtrlStateMachine::path_ready) {
        curr_ctrl_state_machine_ = CtrlStateMachine::start_tracking;
      }
      break;

    case ControlEvent::CONSISTENT_ANGLE_EVENT:
      if (curr_ctrl_state_machine_ == CtrlStateMachine::start_tracking) {
        curr_ctrl_state_machine_ = CtrlStateMachine::tracking_trajectory;
      }
      if (curr_ctrl_state_machine_ == CtrlStateMachine::angle_correction) {
        curr_ctrl_state_machine_ = CtrlStateMachine::tracking_trajectory;
      }
      break;

    case ControlEvent::ANGLE_DEVIATION_EVENT:
      if (curr_ctrl_state_machine_ == CtrlStateMachine::tracking_trajectory) {
        curr_ctrl_state_machine_ = CtrlStateMachine::angle_correction;
      }
      break;

    case ControlEvent::APPROACH_DISTANCE_EVENT:
      if (curr_ctrl_state_machine_ == CtrlStateMachine::angle_correction) {
        curr_ctrl_state_machine_ = CtrlStateMachine::distance_stabilization;
      }
      if (curr_ctrl_state_machine_ == CtrlStateMachine::tracking_trajectory) {
        curr_ctrl_state_machine_ = CtrlStateMachine::distance_stabilization;
      }
      break;

    case ControlEvent::APPROACH_ANGLE_EVENT:
      if (curr_ctrl_state_machine_ == CtrlStateMachine::distance_stabilization) {
        curr_ctrl_state_machine_ = CtrlStateMachine::target_stabilization;
      }
      break;

    case ControlEvent::RESET_CONTROLLER_EVENT:
      curr_ctrl_state_machine_ = CtrlStateMachine::idle;
      break;
  }
}

void PidController::enter_state(const CtrlStateMachine& state) {}

void PidController::enter_start_tracking()
{
  // calculate anchor point
  // this->calculate_anchor_point();

  // calculate angle between robot dir and forward dir
  // yaw to vector2d
  Eigen::Vector2d robot_dir;
  Eigen::Vector2d goal_dir;
  this->calculate_direction_2d(robot_dir, goal_dir);

  double tar;
  double alpha;
  double angleCarToGoal;
  alpha = get_angle(robot_dir, goal_dir);
  angleCarToGoal = abs(alpha * 180 / M_PI);
  tar = alpha * controller_freq_;

  // compute angular with angular PID and update cmd_w_
  set_speed(cmd_w_, calculate_angular_speed(tar, state_.w));
  set_speed(cmd_v_, 0.0);
  this->constrain_speed(cmd_v_, cmd_w_);

  RCLCPP_INFO_STREAM(rclcpp::get_logger("pid_controller"),
                     "=========================== enter_start_tracking ========================");
  RCLCPP_INFO_STREAM(rclcpp::get_logger("pid_controller"),
                     "goal dir:  " << goal_dir.x() << ", " << goal_dir.y());
  RCLCPP_INFO_STREAM(rclcpp::get_logger("pid_controller"),
                     "robot dir:  " << robot_dir.x() << ", " << robot_dir.y());
  RCLCPP_INFO_STREAM(rclcpp::get_logger("pid_controller"), "!!!!!!!! " << alpha << " !!!!!!!!  ");
}

void PidController::enter_tracking_trajectory()
{
  // calculate anchor point
  // this->calculate_anchor_point();

  // calculate angle between robot dir and forward dir
  Eigen::Vector2d robot_dir;
  Eigen::Vector2d goal_dir;
  this->calculate_direction_2d(robot_dir, goal_dir);

  double tar;
  double alpha;
  double angleCarToGoal;
  alpha = get_angle(robot_dir, goal_dir);
  angleCarToGoal = abs(alpha * 180 / M_PI);
  tar = alpha * controller_freq_;
  // compute angular with angular PID and update cmd_w_
  set_speed(cmd_w_, calculate_angular_speed(tar, state_.w));

  // get velocity form odom
  set_speed(cmd_v_, calculate_linear_speed(target_speed_, state_.v));
  // compute

  this->constrain_speed(cmd_v_, cmd_w_);
  RCLCPP_INFO_STREAM(rclcpp::get_logger("pid_controller"),
                     "=========================== enter_tracking_trajectory "
                     "========================");
  RCLCPP_INFO_STREAM(rclcpp::get_logger("pid_controller"),
                     "goal dir:  " << goal_dir.x() << ", " << goal_dir.y());
  RCLCPP_INFO_STREAM(rclcpp::get_logger("pid_controller"),
                     "robot dir:  " << robot_dir.x() << ", " << robot_dir.y());
  RCLCPP_INFO_STREAM(rclcpp::get_logger("pid_controller"), "!!!!!!!! " << alpha << " !!!!!!!!  ");
}

void PidController::enter_angle_correction()
{
  // calculate anchor point
  // this->calculate_anchor_point();

  // calculate angle between robot dir and forward dir
  // yaw to vector2d
  Eigen::Vector2d robot_dir;
  Eigen::Vector2d goal_dir;
  this->calculate_direction_2d(robot_dir, goal_dir);

  double tar;
  double alpha;
  double angleCarToGoal;
  alpha = get_angle(robot_dir, goal_dir);
  angleCarToGoal = abs(alpha * 180 / M_PI);
  tar = alpha * controller_freq_;

  // compute angular with angular PID and update cmd_w_
  set_speed(cmd_w_, calculate_angular_speed(tar, state_.w));
  set_speed(cmd_v_, 0.0);
  this->constrain_speed(cmd_v_, cmd_w_);

  RCLCPP_INFO_STREAM(rclcpp::get_logger("pid_controller"),
                     "=========================== enter_angle_correction ========================");
  RCLCPP_INFO_STREAM(rclcpp::get_logger("pid_controller"),
                     "goal dir:  " << goal_dir.x() << ", " << goal_dir.y());
  RCLCPP_INFO_STREAM(rclcpp::get_logger("pid_controller"),
                     "robot dir:  " << robot_dir.x() << ", " << robot_dir.y());
  RCLCPP_INFO_STREAM(rclcpp::get_logger("pid_controller"), "!!!!!!!! " << alpha << " !!!!!!!!  ");
}

void PidController::enter_distance_stabilization()
{
  // calculate anchor point
  // this->calculate_anchor_point();
  Eigen::Vector2d robot_dir;
  Eigen::Vector2d goal_dir;
  robot_dir << cos(state_.yaw), sin(state_.yaw);
  // final direction is the path direction
  goal_dir << narrow_path_points_[path_target_id_][0] - narrow_path_points_[path_target_id_ - 1][0],
      narrow_path_points_[path_target_id_][1] - narrow_path_points_[path_target_id_ - 1][1];

  double tar;
  double alpha;
  double angleCarToGoal;
  alpha = get_angle(robot_dir, goal_dir);
  angleCarToGoal = abs(alpha * 180 / M_PI);

  tar = alpha * controller_freq_;

  set_speed(cmd_w_, calculate_angular_speed(tar, state_.w));  //  update cmd_w_
  set_speed(cmd_v_, 0.0);

  this->constrain_speed(cmd_v_, cmd_w_);
  RCLCPP_INFO_STREAM(rclcpp::get_logger("pid_controller"),
                     "=========================== enter_distance_stabilization "
                     "========================");
  RCLCPP_INFO_STREAM(rclcpp::get_logger("pid_controller"),
                     "goal dir:  " << goal_dir.x() << ", " << goal_dir.y());
  RCLCPP_INFO_STREAM(rclcpp::get_logger("pid_controller"),
                     "car dir:  " << robot_dir.x() << ", " << robot_dir.y());
  RCLCPP_INFO_STREAM(rclcpp::get_logger("pid_controller"), "!!!!!!!! " << alpha << " !!!!!!!!  ");
}

void PidController::calculate_anchor_point()
{
  path_last_id_ = narrow_path_points_.size() - 1;
  path_target_id_ = calculate_target_index();

  if (path_last_id_ < path_target_id_) {
    set_zero_speed();
    RCLCPP_INFO_STREAM(rclcpp::get_logger("pid_controller"), "error: when computing target index");
  }
}

void PidController::calculate_direction_2d(Eigen::Vector2d& robot_dir, Eigen::Vector2d& anchor_dir)
{
  robot_dir << cos(state_.yaw), sin(state_.yaw);
  anchor_dir << narrow_path_points_[path_target_id_][0] - state_.x,
      narrow_path_points_[path_target_id_][1] - state_.y;
}

double PidController::calculate_angle_deviation()
{
  // calculate anchor point
  this->calculate_anchor_point();

  // calculate angle between robot dir and forward dir
  // yaw to vector2d
  Eigen::Vector2d robot_dir;
  Eigen::Vector2d goal_dir;
  this->calculate_direction_2d(robot_dir, goal_dir);
  return get_angle(robot_dir, goal_dir);  // rad
}

void PidController::write_path_to_file(const std::vector<Eigen::Vector2d> path)
{
  // write result to file
  using namespace std;
  std::ofstream foutP(PATH_RESULT_PATH_, std::ios::app);
  foutP.setf(ios::fixed, ios::floatfield);
  for (int i = 0; i < path.size(); ++i) {
    foutP.precision(0);
    foutP << path_line_index_ / controller_freq_ * 1e9 << ",";
    path_line_index_++;
    foutP.precision(5);
    foutP << path[i].x() << "," << path[i].y() << "," << 0.0 << ","  // z
          << 0.0 << ","                                              // q.w
          << 0.0 << "," << 0.0 << "," << 0.0 << "," << endl;
    foutP.close();
  }
}

void PidController::write_states_to_file(const RobotState& robot_state)
{
  using namespace std;
  std::ofstream foutS(STATES_RESULT_PATH_, std::ios::app);
  foutS.setf(ios::fixed, ios::floatfield);
  foutS.precision(0);
  foutS << state_line_index_ / controller_freq_ * 1e9 << ",";
  state_line_index_++;
  foutS.precision(5);
  foutS << robot_state.x << "," << robot_state.y << "," << robot_state.yaw << ","  // z
        << 0.0 << ","                                                              // q.w
        << 0.0 << "," << 0.0 << "," << 0.0 << "," << endl;
  foutS.close();
}
}  // namespace navigation_manager
}  // namespace qrb