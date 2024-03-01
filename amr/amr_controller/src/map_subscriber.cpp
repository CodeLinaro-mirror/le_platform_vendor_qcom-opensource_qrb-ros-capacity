/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "map_subscriber.h"
#include "amr_status_transporter.h"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include <jsoncpp/json/json.h>
#include <iostream>
#include <fstream>
#include <string>

using OccupancyGrid = nav_msgs::msg::OccupancyGrid;

#define MAP_PATH "map.txt"

namespace amr_controller
{

MapSubscriber::MapSubscriber(
  std::shared_ptr<AMRStateMachine> & state_machine,
  std::shared_ptr<AMRStatusTransporter> & amr_status_transporter,
  const rclcpp::NodeOptions & options)
  : Node("map_sub",options),
  amr_status_transporter_(amr_status_transporter),
  state_machine_(state_machine)
{
  init_subscription();
  read_map();
}

MapSubscriber::~MapSubscriber()
{

}

void MapSubscriber::init_subscription()
{
  using namespace std::placeholders;
  sub_ = create_subscription<OccupancyGrid>(
    "map", 10, std::bind(&MapSubscriber::subscriber_callback, this, _1));
}

void MapSubscriber::subscriber_callback(const OccupancyGrid::SharedPtr map)
{
  if (receive_map_count_ > 1) {
    return;
  }
  RCLCPP_INFO(this->get_logger(), "receive a map info");
  amr_status_transporter_->update_map(*map);
  state_machine_->process_event(Message::AE_FINISH);
  save_map(*map);
  receive_map_count_++;
}

void MapSubscriber::save_map(OccupancyGrid map)
{
  RCLCPP_INFO(this->get_logger(), "start save file");
  Json::Value root;
  root["time_sec"] = Json::Value(map.header.stamp.sec);
  root["time_nanosec"] = Json::Value(map.header.stamp.nanosec);
  Json::Value mapinfo;
  mapinfo["map_width"] = Json::Value(map.info.width);
  mapinfo["map_height"] = Json::Value(map.info.height);
  mapinfo["map_resolution"] = Json::Value(map.info.resolution);
  Json::Value origin;
  origin["x"] = Json::Value(map.info.origin.position.x);
  origin["y"] = Json::Value(map.info.origin.position.y);
  origin["z"] = Json::Value(map.info.origin.position.z);
  mapinfo["origin"] = Json::Value(origin);
  root["map_info"] = Json::Value(mapinfo);

  std::vector<signed char> data = map.data;
  std::vector<signed char>::iterator iter = data.begin();
	while (iter != data.end()){
    root["data"].append(*iter);
    iter++;
  }

  std::ofstream os;
  os.open(MAP_PATH, std::ios::out);
  if (!os.is_open()) {
    RCLCPP_ERROR(this->get_logger(), "open file failed");
    return;
  }
  std::string out = root.toStyledString();
  os << out << std::endl;
  os.flush();
  os.close();
  RCLCPP_INFO(this->get_logger(), "finish save file");
}

bool MapSubscriber::read_map()
{
  std::ifstream fin;
  fin.open(MAP_PATH, std::ios::in);
  if (!fin.is_open()) {
    RCLCPP_ERROR(this->get_logger(), "open file failed and read map failed");
    return false;
  }
  Json::Reader reader;
  Json::Value root;
  Json::Value map_info;
  Json::Value data;
  if (reader.parse(fin, root)) {
    OccupancyGrid map;
    map_info = root["map_info"];
    map.header.stamp.sec = root["time_sec"].asInt();
    map.header.stamp.nanosec = root["time_nanosec"].asInt();
    map.info.width = map_info["map_width"].asInt();
    map.info.height = map_info["map_height"].asInt();
    map.info.resolution = map_info["map_resolution"].asFloat();
    data = root["data"];
    int size = data.size();
    for (int i = 0; i < size; i++) {
      map.data.push_back((signed char)data[i].asInt());
    }
    fin.close();
    state_machine_->process_event(Message::AE_FINISH);
    return true;
  }
  return false;
}
}