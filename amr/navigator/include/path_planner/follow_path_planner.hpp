/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NAVIGATOR_FOLLOW_PATH_PLANNER
#define NAVIGATOR_FOLLOW_PATH_PLANNER

#include <condition_variable>
#include <mutex>
#include <thread>

#include "common/common.hpp"
#include "local_path_planner.hpp"
#include "narrow_path_planner.hpp"

#include "path_planner.hpp"



namespace navigator
{
class FollowPathPlanner : public PathPlanner
{
protected:
  void timer_update() override;

  void ondemand_update(std::vector<point_2d> executing_path, int index) override;
  bool
  start_path_navigation_without_narrow_area(std::vector<std::vector<point_2d>>& path_list) override;

  void create_path_planner_thread(const std::vector<std::vector<point_2d>>& path_list) override;
  void get_current_executing_path(std::vector<point_2d>& path);
  void start_path_navigation_include_narrow_area(
    const std::vector<std::vector<point_2d>>& path_list) override;

private:
  void start_path_navigation_without_p2p(const std::vector<point_2d>& point_list);
  void get_point_array(Path path, std::vector<point_2d>& points, int& point_size);

  int follow_path_type_;

  bool executing_path_is_p2p_;
  char* thread_name_;
  std::vector<point_2d> point_list_;

public:
  void handle_amr_exception() override;
  bool arrive_final_target_point_scope(point_2d& current_point, point_2d& final_point) override;
  bool request_follow_path(Path path, int type);
  void request_stop_navigation();

  FollowPathPlanner(std::shared_ptr<NarrowPathPlanner>& narrow_path_planner,
                    std::shared_ptr<LocalPathPlanner>& local_path_planner,
                    std::shared_ptr<MannualMarker>& manual_marker,
                    std::shared_ptr<NavPlanner>& algorithm,
                    std::shared_ptr<CostMap2DROS>& cost_map_generator,
                    std::shared_ptr<PathPublisher>& pub);

  const static int TYPE_EVEN_POINT_PATH = 1;
  const static int TYPE_KEY_POINT_PATH = 2;
  ~FollowPathPlanner();
};

}  // namespace navigator

#endif
