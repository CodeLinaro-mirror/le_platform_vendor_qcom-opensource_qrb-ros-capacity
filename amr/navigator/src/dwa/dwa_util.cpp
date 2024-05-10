/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "dwa_util.hpp"

namespace navigator
{
DWAUtil::DWAUtil()
{
  limits_ = LocalPathPlannerLimits();
  velocity_x_sample_number_ = 6;   //速度空间，x方向速度采样的个数
  velocity_y_sample_number_ = 6;   //速度空间，y方向速度采样的个数
  velocity_theta_sample_number_ = 20;  //速度空间，角速度方向采样的个数
  global_path_sample_step_ = 0.05;
  sim_time_ = 5;//模拟时长(S), 如果使用模拟时长来模拟轨迹，从速度空间取出的速度很小时，轨迹很短，采样点可能只有一个
  sim_sample_number_ = 20;//模拟轨迹的采样点个数
  sim_dist_granularity_ = 0.1;//采样点之间的直线距离，单位：米
  sim_angle_granularity_ = 1; //采样点之间的角度差值，单位：度
  sim_distance_ = 1; //模拟轨迹的起点和终点的距离,单位：米
}

DWAUtil::~DWAUtil()
{
}

LocalPathPlannerLimits DWAUtil::get_current_limits()
{
  return limits_;
}

void DWAUtil::get_simulation_config(
                             double& sim_time,
                             double& sim_dist_granularity,
                             double& sim_angle_granularity,
                             uint32_t& sim_sample_number,
                             double& sim_distance,
                             Eigen::Vector3f& vsamples)
{
  sim_time = sim_time_;
  sim_dist_granularity = sim_dist_granularity_;
  sim_angle_granularity = sim_angle_granularity_;
  sim_sample_number = sim_sample_number_;
  sim_distance = sim_distance_;
  get_velocity_sample_number(vsamples);
}

void DWAUtil::get_global_path_sample_config(double& global_path_sample_step)
{
  global_path_sample_step = global_path_sample_step_;
}

void DWAUtil::get_velocity_sample_number(Eigen::Vector3f& vsamples)
{
  uint32_t vx_samp, vy_samp, vth_samp;
  vx_samp = velocity_x_sample_number_;
  vy_samp = velocity_y_sample_number_;
  vth_samp = velocity_theta_sample_number_;

  RCLCPP_DEBUG(logger_, "vx_samp=%u, vy_samp=%u, vth_samp=%u,",
                        vx_samp, vy_samp, vth_samp);

  if (vx_samp <= 0) {
    RCLCPP_DEBUG(logger_, "set vx_samples to 50 instead");
    vx_samp = 50;
  }

  if (vy_samp <= 0) {
    RCLCPP_DEBUG(logger_, "set vy_samples to 50 instead");
    vy_samp = 50;
  }

  if (vth_samp <= 0) {
    RCLCPP_DEBUG(logger_, "set vth_samples to 50 instead");
    vth_samp = 50;
  }

  vsamples[0] = vx_samp;
  vsamples[1] = vy_samp;
  vsamples[2] = vth_samp;
}

std::shared_ptr<BinaryCostMap> DWAUtil::get_cost_map()
{
  return costmap_;
}

void DWAUtil::set_cost_map(std::shared_ptr<BinaryCostMap> costmap)
{
  costmap_ = costmap;
}

}  // namespace navigator
