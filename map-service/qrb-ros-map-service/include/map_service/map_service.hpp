//Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
//SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef _MAP_SERVICE_HPP_
#define _MAP_SERVICE_HPP_


#include "map_service_interface/srv/map_query_service.hpp"
#include "map_service_interface/srv/map_update_service.hpp"
#include "map_service_interface/msg/attribute_data.hpp"
#include "map_service_interface/msg/attributes.hpp"
#include "map_service_interface/msg/edges.hpp"
#include "map_service_interface/msg/nodes.hpp"
#include <string>
#include "rvMapService.h"
#include "rclcpp/rclcpp.hpp"
using namespace rv_ms;
class MapServiceNode : public rclcpp::Node
{
public:
  MapServiceNode(std::string node_name);
  ~MapServiceNode();
  void query(const std::shared_ptr<map_service_interface::srv::MapQueryService::Request> request,
          std::shared_ptr<map_service_interface::srv::MapQueryService::Response>      response);
  void update(const std::shared_ptr<map_service_interface::srv::MapUpdateService::Request> request,
          std::shared_ptr<map_service_interface::srv::MapUpdateService::Response>      response);

private:
  std::string map_file_path_, save_map_path_;
  std::string map_service_config_path_;
  std::string node_name_;
  std::shared_ptr<rv_ms::MapService> map_srv_;
  rclcpp::Service<map_service_interface::srv::MapQueryService>::SharedPtr query_service_;
  rclcpp::Service<map_service_interface::srv::MapUpdateService>::SharedPtr update_service_;
  bool inited_=false;
  rv_ms::LayerId obj_layer_;     //There are five layers and objects is layer 2 in the current design.
  float add_thresh_, delete_thresh_;
  bool readConfigFile(std::string path);
};

#endif
