/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "trajectory_drawer.hpp"
#include "binary_cost_map.hpp"
#include <sys/stat.h>
#include <sys/types.h>


namespace navigator
{
TrajectoryDrawer::TrajectoryDrawer()
{
  magnification_ = 100;  // magnification_ > 0
  last_time_stampe_ = 0;
}

TrajectoryDrawer::~TrajectoryDrawer()
{
}

void TrajectoryDrawer::show_trajectories()
{
}

void TrajectoryDrawer::draw_trajectories(
        vector<point_2d> global_path,
        Trajectory best_traj,
        vector<Trajectory> sim_trajs)
{
}

void TrajectoryDrawer::draw_simulation_trajectories(vector<Trajectory> trajs)
{
}

void TrajectoryDrawer::draw_global_path(vector<point_2d> path)
{
}

void TrajectoryDrawer::draw_trajectory(Trajectory traj)
{
}

void TrajectoryDrawer::draw_line(Point start, Point end)
{
}

void TrajectoryDrawer::draw_arc()
{
}

bool TrajectoryDrawer::get_file_name(string& file_name)
{
  return true;
}

void TrajectoryDrawer::convert_to_image_point(double& x, double& y)
{
}

void TrajectoryDrawer::magnification(double& x, double& y)
{
}

void TrajectoryDrawer::draw_amr_angle(Trajectory traj)
{
}

}  // namespace navigator
