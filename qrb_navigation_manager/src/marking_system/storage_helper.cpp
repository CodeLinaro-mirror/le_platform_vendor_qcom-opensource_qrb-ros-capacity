/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "marking_system/storage_helper.hpp"

#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>

#include <chrono>
#include <cstdio>

namespace qrb {
namespace navigation_manager {

StorageHelper::StorageHelper(std::string save_file_path,
                             std::string backup_file_path)
    : save_file_path_(save_file_path), backup_file_path_(backup_file_path),
      logger_(rclcpp::get_logger("storage_helper")) {}

StorageHelper::~StorageHelper() {}

bool StorageHelper::save(std::map<uint8_t, narrow_info> &narrow_info_list) {
  if (!backup()) {
    return false;
  }
  if (!create_parent_dir(save_file_path_)) {
    return false;
  }
  tinyxml2::XMLDocument doc;
  createXMLDocument(doc, narrow_info_list);
  uint8_t res = doc.SaveFile(save_file_path_.c_str());
  if (res != 0) {
    RCLCPP_ERROR(logger_, "save %s failed, res = %d", save_file_path_.c_str(),
                 res);
    return false;
  }
  return true;
}

bool StorageHelper::load(std::map<uint8_t, narrow_info> &narrow_info_list) {
  if (!path_exits(save_file_path_)) {
    return true;
  }
  tinyxml2::XMLDocument doc;
  if (doc.LoadFile(save_file_path_.c_str()) != 0) {
    RCLCPP_ERROR(logger_, "load xml from %s failed", save_file_path_.c_str());
    return false;
  }
  return parseXMLDocument(doc, narrow_info_list);
}

bool StorageHelper::backup() {
  if (!path_exits(save_file_path_)) {
    return true;
  }
  if (path_exits(backup_file_path_) &&
      std::remove(backup_file_path_.c_str()) != 0) {
    RCLCPP_ERROR(logger_, "remove %s failed", backup_file_path_.c_str());
    return false;
  }
  if (!create_parent_dir(backup_file_path_) ||
      std::rename(save_file_path_.c_str(), backup_file_path_.c_str()) != 0) {
    RCLCPP_ERROR(logger_, "rename %s to %s failed", save_file_path_.c_str(),
                 backup_file_path_.c_str());
    return false;
  }
  return true;
}

bool StorageHelper::path_exits(std::string path) {
  return access(path.c_str(), F_OK) == 0;
}

bool StorageHelper::create_parent_dir(std::string file_path) {
  if (file_path.empty()) {
    return true;
  }
  std::size_t start = file_path[0] == '/' ? 1 : 0;
  std::size_t end = std::string::npos;
  while ((end = file_path.find_first_of("/", start)) != std::string::npos) {
    start = end + 1;
    auto dir_path = file_path.substr(0, end);
    if (path_exits(dir_path)) {
      continue;
    }
    if (mkdir(dir_path.c_str(), 0755) != 0) {
      RCLCPP_ERROR(logger_, "create directory failed: %s", dir_path.c_str());
      return false;
    }
  }
  return true;
}

void StorageHelper::createXMLDocument(
    tinyxml2::XMLDocument &doc,
    std::map<uint8_t, narrow_info> &narrow_info_list) {
  doc.InsertFirstChild(doc.NewDeclaration());

  tinyxml2::XMLElement *root = doc.NewElement("narrow");
  doc.InsertEndChild(root);

  auto narrow_path = doc.NewElement("narrow_path");
  auto now = std::chrono::system_clock::now();
  narrow_path->SetAttribute("update_timestamp",
                            std::chrono::system_clock::to_time_t(now));
  root->InsertEndChild(narrow_path);

  auto make_double_element = [&](const char *name, double value) {
    auto e = doc.NewElement(name);
    e->SetText(value);
    return e;
  };

  auto make_empty_element = [&](const char *name) {
    auto e = doc.NewElement(name);
    e->SetText("");
    return e;
  };

  for (const auto &info : narrow_info_list) {
    auto narrow_info = doc.NewElement("narrow_info");
    narrow_info->SetAttribute("id", info.second.id);
    narrow_info->InsertEndChild(
        make_double_element("point1_x", info.second.area.point1_x));
    narrow_info->InsertEndChild(
        make_double_element("point1_y", info.second.area.point1_y));
    narrow_info->InsertEndChild(
        make_double_element("point2_x", info.second.area.point2_x));
    narrow_info->InsertEndChild(
        make_double_element("point2_y", info.second.area.point2_y));
    narrow_info->InsertEndChild(
        make_double_element("point3_x", info.second.area.point3_x));
    narrow_info->InsertEndChild(
        make_double_element("point3_y", info.second.area.point3_y));
    narrow_info->InsertEndChild(
        make_double_element("point4_x", info.second.area.point4_x));
    narrow_info->InsertEndChild(
        make_double_element("point4_y", info.second.area.point4_y));
    if (info.second.marked_point1 != nullptr) {
      narrow_info->InsertEndChild(
          make_double_element("marked_point1_x", info.second.marked_point1->x));
      narrow_info->InsertEndChild(
          make_double_element("marked_point1_y", info.second.marked_point1->y));
      narrow_info->InsertEndChild(make_double_element(
          "marked_point1_angle", info.second.marked_point1->angle));
    } else {
      narrow_info->InsertEndChild(make_empty_element("marked_point1_x"));
      narrow_info->InsertEndChild(make_empty_element("marked_point1_y"));
      narrow_info->InsertEndChild(make_empty_element("marked_point1_angle"));
    }
    if (info.second.marked_point2 != nullptr) {
      narrow_info->InsertEndChild(
          make_double_element("marked_point2_x", info.second.marked_point2->x));
      narrow_info->InsertEndChild(
          make_double_element("marked_point2_y", info.second.marked_point2->y));
      narrow_info->InsertEndChild(make_double_element(
          "marked_point2_angle", info.second.marked_point2->angle));
    } else {
      narrow_info->InsertEndChild(make_empty_element("marked_point2_x"));
      narrow_info->InsertEndChild(make_empty_element("marked_point2_y"));
      narrow_info->InsertEndChild(make_empty_element("marked_point2_angle"));
    }
    root->InsertEndChild(narrow_info);
  }
}

bool StorageHelper::parseXMLDocument(
    tinyxml2::XMLDocument &doc,
    std::map<uint8_t, narrow_info> &narrow_info_list) {
  tinyxml2::XMLElement *root_element = doc.RootElement();
  auto narrow_path = root_element->FirstChildElement("narrow_path");
  if (narrow_path == nullptr) {
    RCLCPP_ERROR(logger_, "can not found <narrow_path> in %s",
                 save_file_path_.c_str());
    return false;
  }

  tinyxml2::XMLElement *e_info = nullptr;

  auto read_double_element = [&](tinyxml2::XMLElement *root, int root_id,
                                 const char *name, double *value,
                                 bool can_empty = false) -> bool {
    tinyxml2::XMLElement *e = root->FirstChildElement(name);
    if (e->GetText() == nullptr) {
      if (can_empty) {
        return true;
      }
      RCLCPP_ERROR(logger_, "read %s is null for narrow id: %d", name, root_id);
      return false;
    }
    if (e->QueryDoubleText(value) != tinyxml2::XMLError::XML_SUCCESS) {
      RCLCPP_ERROR(logger_, "read double value: %s failed for narrow id: %d",
                   name, root_id);
      return false;
    }
    return true;
  };

  for (e_info = root_element->FirstChildElement("narrow_info"); e_info;
       e_info = e_info->NextSiblingElement("narrow_info")) {
    auto id = e_info->IntAttribute("id");
    narrow_info info;
    info.id = id;
    auto point1 = std::make_shared<point_2d>();
    auto point2 = std::make_shared<point_2d>();
    if (!read_double_element(e_info, id, "point1_x", &info.area.point1_x) ||
        !read_double_element(e_info, id, "point1_y", &info.area.point1_y) ||
        !read_double_element(e_info, id, "point2_x", &info.area.point2_x) ||
        !read_double_element(e_info, id, "point2_y", &info.area.point2_y) ||
        !read_double_element(e_info, id, "point3_x", &info.area.point3_x) ||
        !read_double_element(e_info, id, "point3_y", &info.area.point3_y) ||
        !read_double_element(e_info, id, "point4_x", &info.area.point4_x) ||
        !read_double_element(e_info, id, "point4_y", &info.area.point4_y) ||
        !read_double_element(e_info, id, "marked_point1_x", &point1->x, true) ||
        !read_double_element(e_info, id, "marked_point1_y", &point1->y, true) ||
        !read_double_element(e_info, id, "marked_point1_angle", &point1->angle,
                             true) ||
        !read_double_element(e_info, id, "marked_point2_x", &point2->x, true) ||
        !read_double_element(e_info, id, "marked_point2_y", &point2->y, true) ||
        !read_double_element(e_info, id, "marked_point2_angle", &point2->angle,
                             true)) {
      return false;
    }
    info.marked_point1 = point1;
    info.marked_point2 = point2;
    narrow_info_list.emplace(id, info);
    RCLCPP_INFO(
        logger_,
        "Load narrow "
        "info:id=%d,narrow_info(%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f),"
        "marked_point1(%.2f,%.2f,%.2f),marked_point2(%.2f,%.2f,%.2f)",
        id, info.area.point1_x, info.area.point1_y, info.area.point2_x,
        info.area.point2_y, info.area.point3_x, info.area.point3_y,
        info.area.point4_x, info.area.point4_y, info.marked_point1->x,
        info.marked_point1->y, info.marked_point1->angle, info.marked_point2->x,
        info.marked_point2->y, info.marked_point2->angle);
  }
  return true;
}
} // namespace navigation_manager
} // namespace qrb