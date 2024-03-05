/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef MANNUAL_MARKING_HPP_
#define MANNUAL_MARKING_HPP_

#include <bitset>
#include <map>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/pose.hpp"
#include "marking_system/narrow_info.hpp"
#include "marking_system/storage_helper.hpp"
#include "path_publisher.hpp"
#include "rclcpp/rclcpp.hpp"
#include "laser_feature_ros.h"

#define SAVE_FILE_PATH "/home/penwang/Code/ros/amr_controller/amr_controller/trajectory/narrow_path.xml"
#define BAKEUP_FILE_PATH "/home/penwang/Code/ros/amr_controller/amr_controller/trajectory/narrow_path_backup.xml"
//#define SAVE_FILE_PATH "/etc/amr/navigator/narrow_path.xml"
//#define BAKEUP_FILE_PATH "/etc/amr/navigator/narrow_path_backup.xml"

#define NARROW_AREA_ID_START_INDEX 1
#define NARROW_AREA_ID_MAX_INDEX 255

namespace navigator
{
class MannualMarker
{
public:
  MannualMarker(std::shared_ptr<PathPublisher>& pub,
                std::shared_ptr<navigator::LaserFeatureROS>& nav);
  MannualMarker(std::shared_ptr<PathPublisher>& pub);
  MannualMarker();
  ~MannualMarker();

  /**
   * \brief a new narrow area.
   *
   * if add success, return area id, else return 0.
   * id ranges from 1 ~ 255.
   */
  uint8_t add_marked_narrow_area(narrow_area area);

  /**
   * \brief add point into narrow area
   *
   * \param id narrow area id
   * \param point1 the start point of narraw planning
   * \param point2 the start point of narraw planning
   */
  bool add_marked_point(uint8_t id, point_2d point1, point_2d point2);

  uint8_t add_marked_point(point_2d point);

  uint8_t add_marked_narrow_area_and_point(narrow_area area, point_2d point1, point_2d point2);

  std::map<uint8_t, narrow_info> get_marked_narrow_info_list() const;
  std::shared_ptr<narrow_info> get_marked_narrow_info(uint8_t id) const;
  std::shared_ptr<narrow_area> get_marked_narrow_area(uint8_t id) const;
  std::vector<point_2d> get_marked_point_list(uint8_t id) const;

  std::vector<uint8_t> get_marked_narrow_area_id_list() const;
  std::vector<point_2d> get_all_marked_point_list() const;

  uint8_t is_point_in_narrow_area(point_2d point) const;
  bool is_narrow_path(point_2d start_point, point_2d end_point) const;

  bool delete_marked_narrow_area(uint8_t id);
  void delete_all_marked_narrow_area();

  bool delete_marked_point(point_2d point);
  bool delete_all_marked_point(uint8_t id);

  bool is_marked_point(point_2d& point);

  bool check_anchor_point();

private:

  uint8_t get_new_narrow_area_index();

  bool is_point_in_narrow_area(const narrow_area& area, point_2d& point) const;

  bool narrow_area_exist(narrow_area& area, uint8_t& index);

  bool is_narrow_area_same(narrow_area& src, narrow_area& des);

  void save_narrow_area();

  bool is_marked_point_invalid(std::shared_ptr<point_2d> point);

  narrow_info* get_marked_narrow_info(uint8_t id);

  void publish_marked_narrow_info();

  void publish_narrow_info();

  void publish_info(
    std::shared_ptr<point_2d> p1, std::shared_ptr<point_2d> p2, narrow_area& area);

  std::vector<point_2d> get_linear_points(double x1, double y1, double x2, double y2);

  std::map<uint8_t, narrow_info> narrow_info_list_;
  std::shared_ptr<StorageHelper> storage_helper_{ nullptr };
  std::shared_ptr<PathPublisher> narrow_path_pub_;
  std::shared_ptr<navigator::LaserFeatureROS> narrow_nav_;
  std::shared_ptr<std::thread> thread_timer_;
  std::mutex timer_mtx_;
  std::condition_variable timer_cv_;
  rclcpp::Logger logger_{ rclcpp::get_logger("mannual_marker") };
};

}  // namespace navigator

#endif  // MANNUAL_MARKING_HPP_