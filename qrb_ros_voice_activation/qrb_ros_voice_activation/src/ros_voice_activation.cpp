// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "qrb_ros_voice_activation/ros_voice_activation.hpp"

#define VOICE_ACTIVATION_SERVICE_NAME "voice_activation_service"
#define NULL_VA_HANDLE (0)

#define ROSLOG(fmt, args...) RCLCPP_INFO(rclcpp::get_logger("VoiceActivationNode"), fmt, ##args)
#define ROSLOGE(fmt, args...) RCLCPP_ERROR(rclcpp::get_logger("VoiceActivationNode"), fmt, ##args)

namespace qrb_ros
{
namespace voice_activation
{

VoiceActivationNode::VoiceActivationNode(const rclcpp::NodeOptions & options)
  : Node("voice_activation_node", options)
{
  callback_group_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);

  server_ = this->create_service<VoiceActivationServiceRequest>(VOICE_ACTIVATION_SERVICE_NAME,
      std::bind(&VoiceActivationNode::service_callback, this, std::placeholders::_1,
          std::placeholders::_2, std::placeholders::_3),
      rmw_qos_profile_services_default, callback_group_);

  ROSLOG("%s started.", VOICE_ACTIVATION_SERVICE_NAME);
}

VoiceActivationNode::~VoiceActivationNode()
{
  callback_group_.reset();
  server_.reset();
  registered_instances_.clear();
  ROSLOG("%s stopped.", VOICE_ACTIVATION_SERVICE_NAME);
}

void VoiceActivationNode::on_event(VaEventType event,
    void * capture_buffer,
    size_t filled_size,
    uint32_t sample_rate,
    uint32_t channels,
    uint32_t cookie,
    bool restart)
{
  uint32_t va_handle = cookie;
  if (!registered_instances_.count(va_handle)) {
    ROSLOGE("%s(%d) unregistered handle, handle: %d.", __func__, __LINE__, va_handle);
    return;
  }

  static std::map<VaEventType, std::string> va_event_map = {
    { VaEventType::VA_EVENT_ERROR, "VA_EVENT_ERROR" },
    { VaEventType::VA_EVENT_DETECTED, "VA_EVENT_DETECTED" },
    { VaEventType::VA_EVENT_DATA, "VA_EVENT_DATA" },
  };

  ROSLOG("%s(%d) detect event happens, event: %s(0x%X), buffer_size: %d.", __func__, __LINE__,
      va_event_map.at(event).c_str(), va_handle, filled_size);

  std::shared_ptr<VaSession> session = registered_instances_.at(va_handle);
  if (session->va_data_pub.get()) {
    VoiceActivationPublishData publish_data;
    publish_data.cookie = session->client_cookie;
    publish_data.event_id = static_cast<uint32_t>(event);
    publish_data.capture_buffer_size = 0;

    if (event == VaEventType::VA_EVENT_DATA) {
      publish_data.capture_buffer_size = filled_size;
      publish_data.sample_rate = sample_rate;
      publish_data.channels = channels;
    }

    if (publish_data.capture_buffer_size > 0) {
      publish_data.capture_buffer.resize(filled_size);
      memcpy(&(publish_data.capture_buffer[0]), capture_buffer, filled_size);
    }

    ROSLOG("publish event, data size: %d, sr: %d, chn: %d.", filled_size, sample_rate, channels);
    session->va_data_pub->publish(publish_data);
  } else {
    ROSLOG("publisher not running.");
  }

  if (restart && (event != VaEventType::VA_EVENT_ERROR)) {
    ROSLOG("restarting recognition.");
    if (session->va->stop_recognition() != VaErrorType::VA_OK) {
      ROSLOGE("restart recognition (call stop_recognition) failed.");
      return;
    }

    if (session->va->start_recognition() != VaErrorType::VA_OK) {
      ROSLOGE("restart recognition (call start_recognition) failed.");
    }
  }

  ROSLOG("%s(%d) exit.", __func__, __LINE__);
}

VaErrorType VoiceActivationNode::start_va(std::shared_ptr<VoiceActivationAttribute> va_attr,
    uint32_t * ret_handle)
{
  ROSLOG("%s(%d) enter.", __func__, __LINE__);

  VaErrorType ret = VaErrorType::VA_ERR_UNKNOWN;
  std::shared_ptr<VaSession> session(new VaSession);
  uint64_t hndl = (uint64_t)(session.get());
  std::shared_ptr<VoiceActivation> va(new VoiceActivation(va_attr.get(), this, (uint32_t)hndl));

  ret = va->load_sound_model();
  if (ret != VaErrorType::VA_OK) {
    ROSLOGE("load_sound_model failed, sm file: %s.", va_attr->get_sound_model_file().c_str());
    return ret;
  }

  ret = va->start_recognition();
  if (ret != VaErrorType::VA_OK) {
    ROSLOGE("start_recognition failed.");
    return ret;
  }

  session->va = va;
  session->va_handle = (uint32_t)hndl;
  *ret_handle = session->va_handle;
  registered_instances_.insert({ *ret_handle, session });

  ROSLOG("%s(%d) exit, session handle: 0x%X(%d), session: %p, va: %p.", __func__, __LINE__,
      *ret_handle, *ret_handle, session.get(), va.get());
  return ret;
}

VaErrorType VoiceActivationNode::stop_va(uint32_t handle)
{
  ROSLOG("%s(%d) enter.", __func__, __LINE__);

  if (!registered_instances_.count(handle)) {
    ROSLOGE("%s(%d) unregistered handle, handle: %d.", __func__, __LINE__, handle);
    return VaErrorType::VA_ERR_INVLIAD_PARAM;
  }

  std::shared_ptr<VaSession> va_session = registered_instances_.at(handle);
  if (!va_session.get() || !(va_session->va.get())) {
    ROSLOGE("%s(%d) invalid va session.", __func__, __LINE__);
    return VaErrorType::VA_ERR_INVLIAD_PARAM;
  }

  VaErrorType ret = VaErrorType::VA_ERR_UNKNOWN;

  ret = va_session->va->stop_recognition();
  if (ret != VaErrorType::VA_OK) {
    ROSLOGE("stop_recognition failed.");
    return ret;
  }

  ret = va_session->va->unload_sound_model();
  if (ret != VaErrorType::VA_OK) {
    ROSLOGE("unload_sound_model failed.");
    return ret;
  }

  ROSLOG("%s(%d) exit", __func__, __LINE__);
  return ret;
}

void VoiceActivationNode::list_va()
{
  std::map<uint32_t, std::shared_ptr<VaSession>>::iterator itor;
  for (itor = registered_instances_.begin(); itor != registered_instances_.end(); itor++) {
    ROSLOG("handle: 0x%X(%d), va obj: %p", itor->first, itor->first, itor->second->va.get());
  }
}

void VoiceActivationNode::create_topic(std::shared_ptr<VaSession> session)
{
  rclcpp::PublisherOptions pub_options;
  pub_options.use_intra_process_comm = rclcpp::IntraProcessSetting::Enable;
  session->va_data_pub = this->create_publisher<VoiceActivationPublishData>(
      session->topic_name.c_str(), 10, pub_options);
}

void VoiceActivationNode::delete_topic(std::shared_ptr<VaSession> session)
{
  if (session->va_data_pub.get()) {
    session->va_data_pub.reset();
  }
}

void VoiceActivationNode::service_callback(const std::shared_ptr<rmw_request_id_t> request_header,
    const VoiceActivationServiceRequest::Request::SharedPtr req,
    VoiceActivationServiceRequest::Response::SharedPtr resp)
{
  static std::map<std::string, VaCommand> va_cmds_map = {
    { "start_va", VaCommand::START_VA },
    { "stop_va", VaCommand::STOP_VA },
    { "list_va", VaCommand::LIST_VA },
  };

  VaErrorType ret = VaErrorType::VA_ERR_UNKNOWN;
  uint32_t va_handle = 0;

  if (va_cmds_map.count(req->oprt_cmd)) {
    ROSLOG("received service call: %s", req->oprt_cmd.c_str());
    switch (va_cmds_map.at(req->oprt_cmd)) {
      case VaCommand::START_VA: {
        if (req->va_handle == 0) {
          std::shared_ptr<VoiceActivationAttribute> attr(new VoiceActivationAttribute);
          {
            attr->set_sound_model_file(req->sound_model_file)
                ->set_user_defined_model(req->user_defined_model)
                ->set_num_phrases(req->num_phrases)
                ->set_phrase_hex_data(req->phrase_hex_data)
                ->set_second_stage_conf(req->second_stage_conf)
                ->set_user_hex_data(req->user_hex_data)
                ->set_sample_rate(req->sample_rate)
                ->set_channels(req->channels)
                ->set_opaque_enabled(req->opaque_enabled)
                ->set_lab_config(req->lab_enabled, req->lab_duration)
                ->set_pre_roll_duration(req->pre_roll_duration)
                ->set_history_buffer_duration(req->history_buffer_duration)
                ->set_vendor_uuid(req->vendor_uuid);
          }

          ret = start_va(attr, &va_handle);
          if (ret == VaErrorType::VA_OK) {
            std::shared_ptr<VaSession> va_session = registered_instances_.at(va_handle);
            va_session->client_cookie = req->cookie;

            if (req->publish_topic_name != "") {
              ROSLOG("call create_topic, topic_name: %s", req->publish_topic_name.c_str());
              va_session->topic_name = req->publish_topic_name;
              create_topic(va_session);
            }
          }
        }
      } break;
      case VaCommand::STOP_VA: {
        if (req->va_handle) {
          va_handle = req->va_handle;
          ret = stop_va(va_handle);
          if (ret == VaErrorType::VA_OK) {
            std::shared_ptr<VaSession> va_session = registered_instances_.at(va_handle);
            delete_topic(va_session);
            registered_instances_.erase(va_handle);
          }
        }
      } break;
      case VaCommand::LIST_VA: {
        list_va();
        ret = VaErrorType::VA_OK;
        va_handle = 0;
      } break;
      default:
        break;
    }
  }

exit:
  resp->va_handle = va_handle;
  resp->ret = static_cast<int32_t>(ret);
  ROSLOG("service_callback completed");
}

}  // namespace voice_activation
}  // namespace qrb_ros

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(qrb_ros::voice_activation::VoiceActivationNode)
