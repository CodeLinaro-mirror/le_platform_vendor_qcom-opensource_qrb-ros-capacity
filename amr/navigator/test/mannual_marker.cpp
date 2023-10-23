/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "marking_system/mannual_marker.hpp"

#include <gtest/gtest.h>

using namespace navigator;

TEST(marking_system, add_marked_narrow_area)
{
  MannualMarker marker;

  auto id = marker.add_marked_narrow_area({ 1, 1, 2, 2, 3, 3, 4, 4 });
  ASSERT_EQ(id, 1);
  id = marker.add_marked_narrow_area({ 1, 1, 2, 2, 3, 3, 4, 4 });
  id = marker.add_marked_narrow_area({ 1, 1, 2, 2, 3, 3, 4, 4 });
  ASSERT_EQ(id, 3);
  marker.delete_marked_narrow_area(1);
  id = marker.add_marked_narrow_area({ 1, 1, 2, 2, 3, 3, 4, 4 });
  ASSERT_EQ(id, 1);
}

TEST(marking_system, get_marked_narrow_area_id_list)
{
  MannualMarker marker;
  marker.add_marked_narrow_area({ 1, 1, 2, 2, 3, 3, 4, 4 });
  marker.add_marked_narrow_area({ 1, 1, 2, 2, 3, 3, 4, 4 });
  auto list = marker.get_marked_narrow_area_id_list();
  ASSERT_EQ(list.size(), 2);
  ASSERT_EQ(list.at(1), 2);
  marker.delete_all_marked_narrow_area();
  list = marker.get_marked_narrow_area_id_list();
  ASSERT_EQ(list.size(), 0);
}

TEST(marking_system, is_point_in_narrow_area)
{
  MannualMarker marker;
  marker.add_marked_narrow_area({ 0, 0, 10, 0, 0, 10, 10, 10 });
  auto ret = marker.add_marked_point(1, { 20, 20, 0 }, { 1, 1, 0 });
  ASSERT_EQ(ret, false);
  ret = marker.add_marked_point(1, { 5, 5, 0 }, { 1, 1, 0 });
  ASSERT_EQ(ret, true);
}

TEST(marking_system, save_to_file)
{
  StorageHelper helper{ "/tmp/test.xml", "/tmp/test_backup.xml" };
  point_2d points[]{ { 5, 5, 0 }, { 1, 1, 0 } };
  narrow_info info{ 1,
                    { 0, 0, 10, 0, 0, 10, 10, 10 },
                    std::make_shared<point_2d>(points[0]),
                    std::make_shared<point_2d>(points[1]) };
  std::map<uint8_t, narrow_info> data{ { 1, info } };
  auto ret = helper.save(data);
  ASSERT_EQ(ret, true);
  data.clear();
  ASSERT_EQ(data.size(), 0);
  helper.load(data);
  ASSERT_EQ(data.size(), 1);
  ASSERT_EQ(data.at(1).area.point2_x, 10);
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  testing::GTEST_FLAG(filter) = "marking_system.*";
  return RUN_ALL_TESTS();
}