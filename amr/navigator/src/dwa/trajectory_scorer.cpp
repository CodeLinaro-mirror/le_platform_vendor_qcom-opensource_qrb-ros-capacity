/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "trajectory_scorer.hpp"

namespace navigator
{
TrajectoryScorer::TrajectoryScorer()
{
}

TrajectoryScorer::TrajectoryScorer(
               TrajectoryGenerator* generator,
               std::vector<TrajectoryCostFunction*>& scorers,
               DWAUtil* dwa_util)
{
  generator_ = generator;
  scorers_ = scorers;
  dwa_util_ = dwa_util;
}

TrajectoryScorer::~TrajectoryScorer()
{
}

bool TrajectoryScorer::find_best_trajectory(
                          const Eigen::Vector3f& rebot_vel,
                          Trajectory& traj,
                          vector<Trajectory>* all_explored)
{
  Trajectory loop_trajectory;
  Trajectory best_trajectory;
  double loop_trajectory_cost;
  double best_trajectory_cost = -1;
  bool generate_traj_success;
  uint32_t sim_traj_count = 0;
  uint32_t valid_traj_count = 0;
  uint8_t cost_function_id = 1;
  std::vector<Trajectory> best_trajectories;

  for (std::vector<TrajectoryCostFunction*>::iterator cost_function = scorers_.begin();
       cost_function != scorers_.end(); ++cost_function) {
    TrajectoryCostFunction* cost_function_p = *cost_function;
    RCLCPP_DEBUG(logger_, "cost_function_id:%s", function_id_to_string(cost_function_id).c_str());
    if (cost_function_p->prepare() == false) {
      RCLCPP_ERROR(logger_, "Prepare a cost function(%s) failed",
                   function_id_to_string(cost_function_id).c_str());
      return false;
    }
    cost_function_id++;
  }

  while (generator_->has_more_trajectories()) {
    RCLCPP_DEBUG(logger_,
        "====================START_GENERATE_SIMULATION_TRAJECTORY====================");
    generate_traj_success = generator_->generate_next_trajectory(loop_trajectory);
    if (generate_traj_success == false) {
      RCLCPP_DEBUG(logger_, "Generate trajectory failed");
      continue;
    }
    loop_trajectory_cost = score_trajectory(loop_trajectory, best_trajectory_cost);

    if (all_explored != NULL) {
      loop_trajectory.set_cost(loop_trajectory_cost);
      all_explored->push_back(loop_trajectory);
    }
    RCLCPP_DEBUG(logger_, "loop_trajectory_cost=%lf", loop_trajectory_cost);
    if (loop_trajectory_cost >= 0) {
      valid_traj_count++;
      if ((best_trajectory_cost < 0) || (loop_trajectory_cost < best_trajectory_cost)) {
        best_trajectory_cost = loop_trajectory_cost;
        best_trajectory = loop_trajectory;
        //因为又有新的最佳轨迹出现，需要清除之前的最佳轨迹集合，然后再存入最新的最佳轨迹
        best_trajectories.clear();
        best_trajectories.push_back(best_trajectory);
        print_best_trajectory(best_trajectory);
      }

      //当有多个轨迹的cost相等并且是最佳，例如cost=0
      if (loop_trajectory_cost == best_trajectory_cost) {
        //把所有并列的存入一个列表中
        best_trajectories.push_back(loop_trajectory);
      }
    }

    double x_vel = loop_trajectory.get_x_velocity();
    double y_vel = loop_trajectory.get_y_velocity();
    double angular_vel = loop_trajectory.get_angular_velocity();

    sim_traj_count++;
  }

  uint32_t best_trajectories_size = best_trajectories.size();
  if (best_trajectories_size != 0) {
    RCLCPP_DEBUG(logger_,
        "Get the best trajectory from trajectories(size=%u)", best_trajectories_size);
  }

  if (best_trajectories_size > 1) {
    //There are multiple best trajectories
    //So it is necessary to perform smoothing based on the current robot speed
    //and choose the one with the best speed
    get_best_trajectory(rebot_vel, best_trajectory, best_trajectories);
  }

  if (best_trajectory_cost >= 0) {
    traj.set_x_velocity(best_trajectory.get_x_velocity());
    traj.set_y_velocity(best_trajectory.get_y_velocity());
    traj.set_angular_velocity(best_trajectory.get_angular_velocity());
    traj.set_cost(best_trajectory_cost);
    traj.reset_points();
    double px, py, pth;
    for (uint32_t i = 0; i < best_trajectory.get_points_size(); i++) {
      best_trajectory.get_point(i, px, py, pth);
      traj.add_point(px, py, pth);
    }
  }
  if (valid_traj_count != 0) {
    RCLCPP_DEBUG(logger_, "Simulate %u trajectories, found %u is valid", sim_traj_count,
               valid_traj_count);
  }

  return loop_trajectory_cost >= 0;
}

double TrajectoryScorer::score_trajectory(Trajectory& traj, double& best_traj_cost)
{
  double trajectory_cost = 0;
  uint8_t cost_function_id = 1;

  for (std::vector<TrajectoryCostFunction*>::iterator cost_function = scorers_.begin();
       cost_function != scorers_.end(); ++cost_function) {
    TrajectoryCostFunction* cost_function_p = *cost_function;
    std::string func_str = function_id_to_string(cost_function_id);
    if (cost_function_p->get_scale() == 0) {
      RCLCPP_ERROR(logger_,
         "Ignore this cost function(%s) because scale is zero", func_str.c_str());
      continue;
    }

    double cost = cost_function_p->score_trajectory(traj);
    RCLCPP_DEBUG(logger_, "cost(%s) = %lf", func_str.c_str(), cost);

    if (cost < 0) {
      RCLCPP_DEBUG(
          logger_, "Velocity %.3lf, %.3lf, %.3lf discarded by cost function(%s) with cost: %f",
          traj.get_x_velocity(),
          traj.get_y_velocity(),
          traj.get_angular_velocity(),
          func_str.c_str(), cost);
      trajectory_cost = cost;
      break;
    }
    if (cost != 0) {
      cost *= cost_function_p->get_scale();
    }
    trajectory_cost += cost;
    if (best_traj_cost > 0) {
      // Since the smaller the score, the better the trajectory.
      // If the current cumulative score is larger than the best trajectory, it can be ignored
      if (trajectory_cost > best_traj_cost) {
        break;
      }
    }

    cost_function_id++;
  }
  return trajectory_cost;
}

void TrajectoryScorer::get_best_trajectory(
                          const Eigen::Vector3f& rebot_vel,
                          Trajectory& traj,
                          vector<Trajectory>& best_trajs)
{
  uint32_t size = best_trajs.size();
  double current_linear_vel = hypot(rebot_vel[0], rebot_vel[1]);

  double current_angular_vel = rebot_vel[2];

  double traj_linear_vel;
  double traj_x_vel;
  double traj_y_vel;
  double traj_angular_vel;

  double best_rate = -1.0;

  for (uint32_t i = 0; i < size; i++) {
    traj_x_vel = best_trajs[i].get_x_velocity();
    traj_y_vel = best_trajs[i].get_y_velocity();
    traj_angular_vel = best_trajs[i].get_angular_velocity();

    traj_linear_vel = hypot(traj_x_vel, traj_y_vel);

    print_best_trajectory(best_trajs[i]);

    if (traj_linear_vel == 0) {
      continue;
    }

    //使用线速度的差距来选择，不是最优算法
    /*double traj_linear_vel_rate = 0;
    double traj_angular_vel_rate = 0;
    traj_linear_vel_rate = fabs(current_linear_vel - traj_linear_vel) / current_linear_vel;
    if (current_angular_vel != 0) {
      traj_angular_vel_rate = fabs(current_angular_vel - traj_angular_vel) / current_angular_vel;
    }
    double rate = traj_linear_vel_rate + traj_angular_vel_rate;*/

    //使用x速度和y速度的差距和来选择
    double traj_x_vel_rate = 0;
    double traj_y_vel_rate = 0;
    double current_x_vel = rebot_vel[0];
    double current_y_vel = rebot_vel[1];
    double traj_angular_vel_rate = 0;
    if (current_x_vel != 0) {
      traj_x_vel_rate = fabs(current_x_vel - traj_x_vel) / current_x_vel;
    }
    if (current_y_vel != 0) {
      traj_y_vel_rate = fabs(current_y_vel - traj_y_vel) / current_y_vel;
    }
    if (current_angular_vel != 0) {
      traj_angular_vel_rate = fabs(current_angular_vel - traj_angular_vel) / current_angular_vel;
    }
    double rate = traj_x_vel_rate + traj_y_vel_rate + traj_angular_vel_rate;

    if ((best_rate < 0) || (rate < best_rate)) {
      best_rate = rate;
      traj = best_trajs[i];
      RCLCPP_DEBUG(logger_,
          "rate:%lf,traj_x_vel_rate:%lf,traj_y_vel_rate:%lf, angular_rate:%lf,vel_x:%lf,"
		  "vel_y:%lf,vel_the:%lf,traj_x_vel:%lf,traj_y_vel:%lf",
          rate, traj_x_vel_rate, traj_y_vel_rate, traj_angular_vel_rate, rebot_vel[0],
		  rebot_vel[1], rebot_vel[2],traj_x_vel, traj_y_vel);
      print_best_trajectory(traj);
    }
  }
}

std::string TrajectoryScorer::function_id_to_string(uint8_t id)
{
  switch (navigator::CostFunction(id)) {
    case navigator::CostFunction::OSCILLATION:
      return "OscillationCostFunction";
    case navigator::CostFunction::OBSTACLE:
      return "ObstacleCostFunction";
    case navigator::CostFunction::PATH:
      return "PathCostFunction";
    case navigator::CostFunction::GOAL:
      return "GoalCostFunction";
    case navigator::CostFunction::GOAL_FRONT:
      return "GoalFrontCostFunction";
    case navigator::CostFunction::ALIGNMENT:
      return "AlignmentCostFunction";
    case navigator::CostFunction::TWIRLING:
      return "TwirlingCostFunction";
  }
  return "invalid cost function";
}

void TrajectoryScorer::print_best_trajectory(Trajectory& traj)
{
  if (!DEBUG_TRAJECTORY) {
    return;
  }
  double px, py, pth;
  std::string traj_str;
  double vel_x = traj.get_x_velocity();
  double vel_y = traj.get_y_velocity();
  double vel_angle = traj.get_angular_velocity();

  traj_str = "(vel:" + std::to_string(vel_x) +"," + std::to_string(vel_y)
             +"," + std::to_string(vel_angle) +")";
  for (uint32_t i = 0; i < traj.get_points_size(); ++i) {
    traj.get_point(i, px, py, pth);
    traj_str += "["+std::to_string(i)+":"+std::to_string(px) +"," +std::to_string(py) + "]";
  }
  RCLCPP_INFO(logger_, "best traj:%s", traj_str.c_str());
}
}  // namespace navigator