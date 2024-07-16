// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear
#ifndef QRB_VISION_MANAGER__EXECUTOR__EXECUTOR_BASE_HPP_
#define QRB_VISION_MANAGER__EXECUTOR__EXECUTOR_BASE_HPP_

#include <memory>
#include <string>
#include <vector>

#include "qrb_vision_manager/callback_manager.hpp"
#include "qrb_vision_manager/camera_manager.hpp"
#include "qrb_vision_manager/parameter_manager.hpp"

namespace qrb::vision_manager
{
class TaskCommand
{
public:
  const static int START_CAMERA = 101;
  const static int STOP_CAMERA = 102;
  const static int START_VIDEO = 201;
  const static int STOP_VIDEO = 202;
  const static int START_OBJECT_DETECT = 301;
  const static int STOP_OBJECT_DETECT = 302;
  const static int START_IMAGE_SEGEMENT = 401;
  const static int STOP_IMAGE_SEGEMENT = 402;

  const static int START_QR_CODE_CASE_STREAM = 1;
  const static int START_QR_CODE_CASE_FILES = 2;
  const static int STOP_STREAM_CASE = 3;
  const static int STOP_FILE_CASE = 4;

  const static int PIPELINE_CREATE = 257;
  const static int PIPELINE_DESTROY = 258;
  const static int PIPELINE_LOAD = 259;
  const static int PIPELINE_UNLOAD = 3;
};

class ExecutorBase
{
public:
  ExecutorBase(std::shared_ptr<CallbackManager>& cb_manager, const uint8_t camera_id);

  ~ExecutorBase()
  {
    parameter_manager_ = nullptr;
    camera_manager_ = nullptr;
  }

  const uint8_t get_camera_id() const
  {
    return camera_id_;
  }

  virtual bool enable(int height, int width)
  {
    return false;
  }

  virtual bool stop(int height = 0, int width = 0)
  {
    return false;
  }

  virtual bool notify_resolution_request(int height, int width)
  {
    return false;
  }

  const static std::string CAMERA;
  const static std::string VIDEO;
  const static std::string OBJECT_DETECT;
  const static std::string IMAGE_SEGEMENT;
  const static std::string QRCODE_DETECT;

protected:
  virtual const std::string& get_topic_name(int height, int width)
  {
    return "";
  }

  bool get_camera_node_info(ComponentInfo& component_info, bool& need_resize, int& camera_height,
                            int& camera_width, int require_height = 0, int require_width = 0);

  bool get_resize_node_info(ComponentInfo& component_info, int require_height, int require_width);

  bool get_color_convert_node_info(ComponentInfo& component_info, int require_type = 0);

  bool get_parameter_from_node_info(NodeInfo info, std::string parameter_name, int& index);

  std::shared_ptr<ParameterManager> parameter_manager_;
  std::shared_ptr<CameraManager> camera_manager_;
  std::shared_ptr<CallbackManager> cb_manager_;
  std::vector<ComponentStatus> status_list_;
  uint8_t camera_id_;
  int pipeline_id_{ -1 };
};
}  // namespace qrb::vision_manager
#endif
