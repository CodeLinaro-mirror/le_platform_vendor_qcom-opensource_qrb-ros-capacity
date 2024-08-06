// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear
#include "qrb_vision_manager/executor/executor_base.hpp"

#include <iostream>

namespace qrb::vision_manager
{
const std::string ExecutorBase::CAMERA = "camera";
const std::string ExecutorBase::VIDEO = "video";
const std::string ExecutorBase::OBJECT_DETECT = "object_detect";
const std::string ExecutorBase::IMAGE_SEGEMENT = "image_segement";
const std::string ExecutorBase::QRCODE_DETECT = "qrcode_detect";

ExecutorBase::ExecutorBase(std::shared_ptr<CallbackManager>& cb_manager, const uint8_t camera_id)
  : cb_manager_(cb_manager), camera_id_(camera_id)
{
  parameter_manager_ = ParameterManager::get_instance();
  camera_manager_ = CameraManager::get_instance();
}

bool ExecutorBase::get_parameter_from_node_info(NodeInfo info, std::string parameter_name,
                                                int& index)
{
  auto it =
      std::find(info.parameter_name_list.begin(), info.parameter_name_list.end(), parameter_name);
  if (it == info.parameter_name_list.end()) {
    return false;
  }
  index = std::distance(info.parameter_name_list.begin(), it);
  return true;
}

bool ExecutorBase::get_camera_node_info(ComponentInfo& component_info, bool& need_resize,
                                        int& camera_height, int& camera_width, int require_height,
                                        int require_width)
{
  NodeInfo info;
  std::string node_name = "camera_" + std::to_string(camera_id_);
  need_resize = false;
  bool ret = parameter_manager_->get_node_parameter(node_name, info);
  if (!ret) {
    std::cout << "can not find this node parameter: " << node_name << std::endl;
    return false;
  }
  component_info.node_name = node_name;
  component_info.package_name = info.package_name;
  component_info.plugin_name = info.plugin_name;
  component_info.pub_topic_name = info.pub_topic_name;
  component_info.sub_topic_name = info.sub_topic_name;

  int index;
  std::string camera_id = "cameraId,int," + std::to_string(camera_id_);
  component_info.parameters.push_back(camera_id);

  ret = get_parameter_from_node_info(info, "camera_info_path", index);
  if (!ret) {
    std::cout << "can not find camera info parameter" << std::endl;
    return false;
  }
  std::string camera_info = info.parameter_list.at(index)[0] + "," +
                            info.parameter_list.at(index)[1] + "," +
                            info.parameter_list.at(index)[2];
  component_info.parameters.push_back(camera_info);

  ret = get_parameter_from_node_info(info, "height", index);
  if (!ret) {
    std::cout << "can not find height parameter" << std::endl;
    return false;
  }
  std::string height_param =
      info.parameter_list.at(index)[0] + "," + info.parameter_list.at(index)[1] + ",";
  std::vector<std::string> support_height = info.parameter_list.at(index);
  ret = get_parameter_from_node_info(info, "width", index);
  if (!ret) {
    std::cout << "can not find width parameter" << std::endl;
    return false;
  }
  std::string width_param =
      info.parameter_list.at(index)[0] + "," + info.parameter_list.at(index)[1] + ",";
  std::vector<std::string> support_width = info.parameter_list.at(index);

  if (support_height.size() <= 2 || support_width.size() <= 2 ||
      support_height.size() != support_width.size()) {
    return false;
  }

  bool height_order = std::stoi(support_height[2]) > std::stoi(*(support_height.end() - 1));
  bool width_order = std::stoi(support_width[2]) > std::stoi(*(support_width.end() - 1));

  if (height_order != width_order) {
    return false;
  }
  if (require_height == 0 && require_width == 0) {
    height_param += height_order ? *(support_height.end() - 1) : support_height[2];
    camera_height =
        height_order ? std::stoi(*(support_height.end() - 1)) : std::stoi(support_height[2]);
    width_param += width_order ? *(support_width.end() - 1) : support_width[2];
    camera_width =
        width_order ? std::stoi(*(support_width.end() - 1)) : std::stoi(support_width[2]);
    component_info.parameters.push_back(height_param);
    component_info.parameters.push_back(width_param);
    return true;
  }

  int i = height_order ? support_height.size() - 1 : 2;
  for (;;) {
    camera_height = std::stoi(support_height[i]);
    camera_width = std::stoi(support_width[i]);
    if (camera_height >= require_height && camera_width >= require_width) {
      height_param += support_height[i];
      width_param += support_width[i];
      need_resize = camera_height != require_height || camera_width != require_width;
      break;
    }
    if (height_order) {
      if (i == 2) {
        height_param += support_height[i];
        width_param += support_width[i];
        need_resize = true;
        return false;
      }
      i--;
    } else {
      if (i == support_height.size() - 1) {
        height_param += support_height[i];
        width_param += support_width[i];
        need_resize = true;
        return false;
      }
      i++;
    }
  }
  component_info.parameters.push_back(height_param);
  component_info.parameters.push_back(width_param);
  return true;
}

bool ExecutorBase::get_resize_node_info(ComponentInfo& component_info, int require_height,
                                        int require_width)
{
  NodeInfo info;
  bool ret = parameter_manager_->get_node_parameter("resize", info);
  if (!ret) {
    std::cout << "can not find this node parameter: resize" << std::endl;
    return false;
  }
  component_info.node_name = "resize";
  component_info.package_name = info.package_name;
  component_info.plugin_name = info.plugin_name;
  component_info.pub_topic_name = info.pub_topic_name;
  component_info.sub_topic_name = info.sub_topic_name;

  int index;
  ret = get_parameter_from_node_info(info, "width", index);
  if (!ret) {
    std::cout << "can not find width parameter" << std::endl;
    return false;
  }
  std::string width_param = info.parameter_list.at(index)[0] + "," +
                            info.parameter_list.at(index)[1] + "," + std::to_string(require_width);
  component_info.parameters.push_back(width_param);

  ret = get_parameter_from_node_info(info, "height", index);
  if (!ret) {
    std::cout << "can not find height parameter" << std::endl;
    return false;
  }
  std::string height_param = info.parameter_list.at(index)[0] + "," +
                             info.parameter_list.at(index)[1] + "," +
                             std::to_string(require_height);
  component_info.parameters.push_back(height_param);
  return true;
}

bool ExecutorBase::get_color_convert_node_info(ComponentInfo& component_info, int require_type)
{
  NodeInfo info;
  bool ret = parameter_manager_->get_node_parameter("color_convert", info);
  if (!ret || require_type >= 2) {
    std::cout << "can not find this node parameter: color-convert" << std::endl;
    return false;
  }
  component_info.node_name = "color_convert";
  component_info.package_name = info.package_name;
  component_info.plugin_name = info.plugin_name;
  component_info.pub_topic_name = info.pub_topic_name;
  component_info.sub_topic_name = info.sub_topic_name;

  int index;
  ret = get_parameter_from_node_info(info, "conversion_type", index);
  if (!ret) {
    std::cout << "can not find conversion_type parameter" << std::endl;
    return false;
  }
  std::string convert_param = info.parameter_list.at(index)[0] + "," +
                              info.parameter_list.at(index)[1] + "," +
                              info.parameter_list.at(index)[require_type + 2];
  component_info.parameters.push_back(convert_param);
  return true;
}

}  // namespace qrb::vision_manager
