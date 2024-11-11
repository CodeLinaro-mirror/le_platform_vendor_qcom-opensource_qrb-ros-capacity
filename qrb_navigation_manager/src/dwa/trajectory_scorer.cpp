/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "trajectory_scorer.hpp"

namespace qrb {
namespace navigation_manager {

TrajectoryScorer::TrajectoryScorer() {}

TrajectoryScorer::TrajectoryScorer(
    TrajectoryGenerator *generator,
    std::vector<TrajectoryCostFunction *> &scorers, DWAUtil *dwa_util) {
  generator_ = generator;
  scorers_ = scorers;
  dwa_util_ = dwa_util;
  traj_id_ = 1;
}

TrajectoryScorer::~TrajectoryScorer() {}

bool TrajectoryScorer::find_best_trajectory(const Eigen::Vector3f &rebot_vel,
                                            Trajectory &traj,
                                            vector<Trajectory> *all_explored,
                                            bool is_last) {
  Trajectory loop_trajectory;
  Trajectory best_trajectory;
  double loop_trajectory_cost;
  double best_trajectory_cost = -1;
  bool generate_traj_success;
  uint32_t sim_traj_count = 0;
  uint32_t valid_traj_count = 0;
  uint8_t cost_function_id = 1;
  std::vector<Trajectory> best_trajectories;

  for (std::vector<TrajectoryCostFunction *>::iterator cost_function =
           scorers_.begin();
       cost_function != scorers_.end(); ++cost_function) {
    TrajectoryCostFunction *cost_function_p = *cost_function;
    RCLCPP_DEBUG(logger_, "cost_function_id:%s",
                 cost_function_p->get_function_name().c_str());
    if (cost_function_p->prepare() == false) {
      RCLCPP_ERROR(logger_, "Prepare a cost function(%s) failed",
                   function_id_to_string(cost_function_id).c_str());
      return false;
    }
    cost_function_id++;
  }

  while (generator_->has_more_trajectories()) {
    RCLCPP_DEBUG(logger_, "=====START_GENERATE_SIMULATION_TRAJECTORY======");
    generate_traj_success =
        generator_->generate_next_trajectory(loop_trajectory);
    if (generate_traj_success == false) {
      RCLCPP_DEBUG(logger_, "Generate trajectory failed");
      continue;
    }
    loop_trajectory.set_id(traj_id_++);
    loop_trajectory_cost =
        score_trajectory(loop_trajectory, best_trajectory_cost, is_last);

    if (all_explored != NULL) {
      loop_trajectory.set_cost(loop_trajectory_cost);
      all_explored->push_back(loop_trajectory);
    }
    RCLCPP_DEBUG(logger_,
                 "traj_id=%d, loop_trajectory_cost=%lf, shape_cost=%lf",
                 loop_trajectory.get_id(), loop_trajectory_cost,
                 loop_trajectory.get_shape_cost());
    if (loop_trajectory_cost >= 0) {
      valid_traj_count++;
      if ((best_trajectory_cost < 0) ||
          (loop_trajectory_cost < best_trajectory_cost)) {
        best_trajectory_cost = loop_trajectory_cost;
        best_trajectory = loop_trajectory;
        // Because there are new optimal trajectories appearing,
        // it is necessary to clear the previous set of optimal trajectories
        // and then store the latest set of optimal trajectories
        best_trajectories.clear();
        best_trajectories.push_back(best_trajectory);
        print_best_trajectory(best_trajectory);
      }

      // When the cost of multiple trajectories is equal and optimal, for
      // example, cost=0
      if (loop_trajectory_cost == best_trajectory_cost) {
        // Put all parallel items in one list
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
    RCLCPP_DEBUG(logger_, "Get the best trajectory from trajectories(size=%u)",
                 best_trajectories_size);
  }

  if (best_trajectories_size > 1) {
    // There are multiple best trajectories
    // So it is necessary to perform smoothing based on the current robot speed
    // and choose the one with the best speed
    get_best_trajectory(rebot_vel, best_trajectory, best_trajectories);
  }

  best_trajectory_cost = best_trajectory.get_cost();

  if (best_trajectory_cost >= 0) {
    double shape_cost = best_trajectory.get_shape_cost();
    if (shape_cost == 0) {
      RCLCPP_DEBUG(logger_, "Current best trajectory is valid");
    } else {
      RCLCPP_DEBUG(logger_, "find_best_trajectory_again, shape_cost=%f",
                   shape_cost);
      find_best_trajectory_again(*all_explored, best_trajectory);
    }

    best_trajectory_cost = best_trajectory.get_cost();

    traj.set_x_velocity(best_trajectory.get_x_velocity());
    traj.set_y_velocity(best_trajectory.get_y_velocity());
    traj.set_angular_velocity(best_trajectory.get_angular_velocity());
    traj.set_cost(best_trajectory.get_cost());
    traj.reset_points();
    double px, py, pth;
    for (uint32_t i = 0; i < best_trajectory.get_points_size(); i++) {
      best_trajectory.get_point(i, px, py, pth);
      traj.add_point(px, py, pth);
    }

    traj.set_shape_cost(best_trajectory.get_shape_cost());
    traj.reset_shape_points();
    for (uint32_t i = 0; i < best_trajectory.get_shape_points_size(); i++) {
      best_trajectory.get_shape_point(i, px, py, pth);
      traj.add_shape_point(px, py, pth);
    }

    traj.set_id(best_trajectory.get_id());

    RCLCPP_DEBUG(logger_,
                 "Find best trajectory, id=%d, cost=%lf, shape_cost=%lf, "
                 "best_trajectory_cost=%lf",
                 traj.get_id(), traj.get_cost(), traj.get_shape_cost(),
                 best_trajectory_cost);
  }
  if (valid_traj_count != 0) {
    RCLCPP_DEBUG(logger_, "Simulate %u trajectories, found %u is valid",
                 sim_traj_count, valid_traj_count);
  }

  return best_trajectory_cost >= 0;
}

double TrajectoryScorer::score_trajectory(Trajectory &traj,
                                          double &best_traj_cost,
                                          bool is_last) {
  double trajectory_cost = 0;
  uint8_t cost_function_id = 1;

  for (std::vector<TrajectoryCostFunction *>::iterator cost_function =
           scorers_.begin();
       cost_function != scorers_.end(); ++cost_function) {
    TrajectoryCostFunction *cost_function_p = *cost_function;
    std::string func_str = cost_function_p->get_function_name();
    if (cost_function_p->get_scale() == 0) {
      RCLCPP_ERROR(logger_,
                   "Ignore this cost function(%s) because scale is zero",
                   func_str.c_str());
      continue;
    }

    double cost = cost_function_p->score_trajectory(traj, is_last);
    RCLCPP_DEBUG(logger_, "cost(%s) = %lf", func_str.c_str(), cost);

    if (cost < 0) {
      RCLCPP_DEBUG(logger_,
                   "Velocity %.3lf, %.3lf, %.3lf discarded by cost "
                   "function(%s) with cost: %f",
                   traj.get_x_velocity(), traj.get_y_velocity(),
                   traj.get_angular_velocity(), func_str.c_str(), cost);
      trajectory_cost = cost;
      break;
    }
    if (cost != 0) {
      cost *= cost_function_p->get_scale();
    }
    trajectory_cost += cost;
    if (best_traj_cost > 0) {
      // Since the smaller the score, the better the trajectory.
      // If the current cumulative score is larger than the best trajectory, it
      // can be ignored
      if (trajectory_cost > best_traj_cost) {
        break;
      }
    }

    cost_function_id++;
  }
  return trajectory_cost;
}

void TrajectoryScorer::get_best_trajectory(const Eigen::Vector3f &rebot_vel,
                                           Trajectory &traj,
                                           vector<Trajectory> &best_trajs) {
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

    // Using the difference in linear velocity to choose is not the optimal
    // algorithm
    /*double traj_linear_vel_rate = 0;
    double traj_angular_vel_rate = 0;
    traj_linear_vel_rate = fabs(current_linear_vel - traj_linear_vel) /
    current_linear_vel; if (current_angular_vel != 0) { traj_angular_vel_rate =
    fabs(current_angular_vel - traj_angular_vel) / current_angular_vel;
    }
    double rate = traj_linear_vel_rate + traj_angular_vel_rate;*/

    // Use the difference between x speed and y speed to choose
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
      traj_angular_vel_rate =
          fabs(current_angular_vel - traj_angular_vel) / current_angular_vel;
    }
    double rate = traj_x_vel_rate + traj_y_vel_rate + traj_angular_vel_rate;

    if ((best_rate < 0) || (rate < best_rate)) {
      best_rate = rate;
      traj = best_trajs[i];
      RCLCPP_DEBUG(logger_,
                   "rate:%lf,traj_x_vel_rate:%lf,traj_y_vel_rate:%lf, "
                   "angular_rate:%lf,vel_x:%lf,"
                   "vel_y:%lf,vel_the:%lf,traj_x_vel:%lf,traj_y_vel:%lf",
                   rate, traj_x_vel_rate, traj_y_vel_rate,
                   traj_angular_vel_rate, rebot_vel[0], rebot_vel[1],
                   rebot_vel[2], traj_x_vel, traj_y_vel);
      print_best_trajectory(traj);
    }
  }
}

std::string TrajectoryScorer::function_id_to_string(uint8_t id) {
  switch (navigation_manager::CostFunction(id)) {
  case navigation_manager::CostFunction::OSCILLATION:
    return "OscillationCostFunction";
  case navigation_manager::CostFunction::OBSTACLE:
    return "ObstacleCostFunction";
  case navigation_manager::CostFunction::PATH:
    return "PathCostFunction";
  case navigation_manager::CostFunction::GOAL:
    return "GoalCostFunction";
  case navigation_manager::CostFunction::GOAL_FRONT:
    return "GoalFrontCostFunction";
  case navigation_manager::CostFunction::ALIGNMENT:
    return "AlignmentCostFunction";
  case navigation_manager::CostFunction::TWIRLING:
    return "TwirlingCostFunction";
  }
  return "invalid cost function";
}

void TrajectoryScorer::print_best_trajectory(Trajectory &traj) {
  if (!DEBUG_TRAJECTORY) {
    return;
  }
  double px, py, pth;
  std::string traj_str;
  double vel_x = traj.get_x_velocity();
  double vel_y = traj.get_y_velocity();
  double vel_angle = traj.get_angular_velocity();

  traj_str = "(vel:" + std::to_string(vel_x) + "," + std::to_string(vel_y) +
             "," + std::to_string(vel_angle) + ")";
  for (uint32_t i = 0; i < traj.get_points_size(); ++i) {
    traj.get_point(i, px, py, pth);
    traj_str += "[" + std::to_string(i) + ":" + std::to_string(px) + "," +
                std::to_string(py) + "]";
  }
  RCLCPP_INFO(logger_, "best traj:%s", traj_str.c_str());
}

void TrajectoryScorer::print_cost(vector<Trajectory> &all_explored) {
  if (!DEBUG_TRAJECTORY) {
    return;
  }

  std::string cost_str = "";
  uint32_t len = all_explored.size();
  for (uint32_t i = 0; i < len; ++i) {
    Trajectory traj = all_explored[i];
    double cost = traj.get_cost();
    double shape_cost = traj.get_shape_cost();
    cost_str +=
        "(" + std::to_string(cost) + "," + std::to_string(shape_cost) + ")";
  }
  RCLCPP_INFO(logger_, "cost:%s", cost_str.c_str());
}

void TrajectoryScorer::find_best_trajectory_again(
    vector<Trajectory> &all_explored, Trajectory &best) {
  double best_cost = -1;
  Trajectory best_traj;
  bool all_traj_shape_is_obstacle = true;

  uint32_t len = all_explored.size();
  for (uint32_t i = 0; i < len; ++i) {
    Trajectory traj = all_explored[i];
    double shape_cost = traj.get_shape_cost();
    if (shape_cost == 0) {
      double cost = traj.get_cost();
      if (best_cost < 0) {
        best_traj = traj;
        best_cost = cost;
      } else {
        if (cost < best_cost) {
          best_traj = traj;
          best_cost = cost;
        }
      }
      all_traj_shape_is_obstacle = false;
    }
  }

  print_cost(all_explored);

  if (!all_traj_shape_is_obstacle) {
    copy_trajectory(best_traj, best);
    RCLCPP_DEBUG(logger_,
                 "=====================A trajectory "
                 "shape(cost=%f,shape_cost=%f) is not obstacle",
                 best.get_cost(), best.get_shape_cost());
    return;
  }

  // the shape of all trajectories is on obstacle
  // choose the least shape_cost and cost of all trajectories

  // step 1, confirm the least shape_cost
  double best_shape_cost = -1;
  for (uint32_t i = 0; i < len; ++i) {
    Trajectory traj = all_explored[i];
    double shape_cost = traj.get_shape_cost();
    if (best_shape_cost < 0) {
      best_shape_cost = shape_cost;
    } else {
      if (shape_cost < best_shape_cost) {
        best_shape_cost = shape_cost;
      }
    }
  }
  RCLCPP_DEBUG(logger_, "+++++++++++++++++++confirm the least shape_cost=%f",
               best_shape_cost);

  // step 2, get the all trajectories that shape_cost is the least
  vector<Trajectory> tmp;
  for (uint32_t i = 0; i < len; ++i) {
    Trajectory traj = all_explored[i];
    double shape_cost = traj.get_shape_cost();
    if (shape_cost == best_shape_cost) {
      tmp.push_back(traj);
    }
  }
  RCLCPP_DEBUG(logger_,
               "+++++++++++++++++++get the all trajectories that shape_cost is "
               "the least, size=%ld",
               tmp.size());

  // step 3, choose the least cost
  best_cost = -1;
  len = tmp.size();
  for (uint32_t i = 0; i < len; ++i) {
    Trajectory traj = tmp[i];
    double cost = traj.get_cost();
    if (best_cost < 0) {
      best_traj = traj;
      best_cost = cost;
    } else {
      if (cost < best_cost) {
        best_traj = traj;
        best_cost = cost;
      }
    }
  }
  copy_trajectory(best_traj, best);
  RCLCPP_DEBUG(logger_,
               "+++++++++++++++++++Choose the least shape_cost and cost "
               "trajectory(cost=%f,shape_cost=%f) from all trajectories",
               best.get_cost(), best.get_shape_cost());
}

void TrajectoryScorer::copy_trajectory(Trajectory &src, Trajectory &dest) {
  dest.set_x_velocity(src.get_x_velocity());
  dest.set_y_velocity(src.get_y_velocity());
  dest.set_angular_velocity(src.get_angular_velocity());
  dest.set_cost(src.get_cost());
  dest.reset_points();
  double px, py, pth;
  for (uint32_t i = 0; i < src.get_points_size(); i++) {
    src.get_point(i, px, py, pth);
    dest.add_point(px, py, pth);
  }
  dest.set_shape_cost(src.get_shape_cost());
  dest.reset_shape_points();
  for (uint32_t i = 0; i < src.get_shape_points_size(); i++) {
    src.get_shape_point(i, px, py, pth);
    dest.add_shape_point(px, py, pth);
  }
  dest.set_id(src.get_id());
}
} // namespace navigation_manager
} // namespace qrb