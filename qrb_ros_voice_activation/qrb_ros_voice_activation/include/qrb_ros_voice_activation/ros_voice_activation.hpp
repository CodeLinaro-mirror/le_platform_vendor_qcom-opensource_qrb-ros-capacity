// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_ROS_VOICE_ACTIVATION__VOICE_ACTIVATION_HPP_
#define QRB_ROS_VOICE_ACTIVATION__VOICE_ACTIVATION_HPP_

#include <map>
#include <rclcpp/rclcpp.hpp>
#include <string>

#include "qrb_ros_voice_activation_msgs/msg/voice_activation_publish_data.hpp"
#include "qrb_ros_voice_activation_msgs/srv/voice_activation.hpp"
#include "qrb_voice_activation/voice_activation.hpp"

using namespace qrb::voice_activation;

namespace qrb_ros
{
namespace voice_activation
{

using VoiceActivationServiceRequest = qrb_ros_voice_activation_msgs::srv::VoiceActivation;
using VoiceActivationPublishData = qrb_ros_voice_activation_msgs::msg::VoiceActivationPublishData;

enum class VaCommand
{
  START_VA = 0x1000,
  STOP_VA,
  LIST_VA,
};

typedef struct _VaSession
{
  std::shared_ptr<VoiceActivation> va;
  std::string topic_name;
  uint32_t va_handle;
  uint32_t client_cookie;
  rclcpp::Publisher<VoiceActivationPublishData>::SharedPtr va_data_pub;
} VaSession;

class VoiceActivationNode : public rclcpp::Node, public VoiceActivationListener
{
public:
  VoiceActivationNode(const rclcpp::NodeOptions & options);
  ~VoiceActivationNode();

  void on_event(VaEventType event,
      void * capture_buffer,
      size_t filled_size,
      uint32_t sample_rate,
      uint32_t channels,
      uint32_t cookie,
      bool restart) override;

private:
  void service_callback(const std::shared_ptr<rmw_request_id_t> request_header,
      const VoiceActivationServiceRequest::Request::SharedPtr req,
      VoiceActivationServiceRequest::Response::SharedPtr resp);

  VaErrorType start_va(std::shared_ptr<VoiceActivationAttribute> va_attr, uint32_t * ret_handle);
  VaErrorType stop_va(uint32_t handle);
  void list_va();
  void create_topic(std::shared_ptr<VaSession> session);
  void delete_topic(std::shared_ptr<VaSession> session);

  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp::Service<VoiceActivationServiceRequest>::SharedPtr server_;
  std::map<uint32_t, std::shared_ptr<VaSession>> registered_instances_;
};  // class VoiceActivationNode

}  // namespace voice_activation
}  // namespace qrb_ros

#endif  // QRB_ROS_VOICE_ACTIVATION__VOICE_ACTIVATION_HPP_
