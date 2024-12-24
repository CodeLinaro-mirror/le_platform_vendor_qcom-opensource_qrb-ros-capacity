/*
**************************************************************************************************
* Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
* SPDX-License-Identifier: BSD-3-Clause-Clear
**************************************************************************************************
*/

#ifndef QRB_ROS_VIDEO__VIDEO_NODE_HPP_
#define QRB_ROS_VIDEO__VIDEO_NODE_HPP_

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <string>

namespace qrb_ros
{
namespace video
{
template <typename InputMessageT, typename OutputMessageT>
class VideoNode : public rclcpp::Node
{
public:
  VideoNode(const std::string & node_name, const rclcpp::NodeOptions & options)
    : Node(node_name, options)
    , pixel_format(declare_parameter<std::string>("pixel-format", "nv12"))
    , format(declare_parameter<std::string>("format", "h264"))
  {
    RCLCPP_INFO(get_logger(), "VideoNode %s has been started.", node_name.c_str());

    subscription = this->template create_subscription<InputMessageT>(
        "input", 10, [this](const InputMessageT & msg) { handle_message(msg); });

    publisher = this->create_publisher<OutputMessageT>("output", 10);

    // format: ROS_VIDEO_DEBUG=<node_name1>:<debug_level>,<node_name2>:<debug_level>
    debug_level = ERROR;
    char * level = getenv("ROS_VIDEO_DEBUG");
    if (level != nullptr) {
      char * token = strtok(level, ",");
      while (token != nullptr) {
        if (strncmp(node_name.c_str(), token, node_name.size()) == 0) {
          debug_level = strtoul(token + node_name.size() + 1, nullptr, 16);
        }
        token = strtok(nullptr, ",");
      }
    }
  }

protected:
  std::string pixel_format;
  std::string format;
  uint32_t debug_level;

  constexpr static uint32_t ERROR = 0x1;
  constexpr static uint32_t WARNING = 0x2;
  constexpr static uint32_t INFO = 0x4;

  typename rclcpp::Subscription<InputMessageT>::SharedPtr subscription;
  typename rclcpp::Publisher<OutputMessageT>::SharedPtr publisher;

  virtual bool handle_message(const InputMessageT & msg) = 0;
};

class Stats
{
public:
  explicit Stats(const std::shared_ptr<rclcpp::Node> & node)
  {
    node_ = node;
    counter_ = { 0, 0 };
    total_latency_ = { 0, 0 };
    total_bitrate_ = { 0, 0 };
    interval_ = 2000;
  }

  virtual ~Stats()
  {
    thread_exit_ = true;
    if (thread_.joinable())
      thread_.join();
  }

protected:
  constexpr static int etb = 0;
  constexpr static int fbd = 1;

  uint64_t timeval_to_uint64(timeval value) { return value.tv_sec * 1000000 + value.tv_usec; }

  void log_statistic(uint64_t elapsed)
  {
    std::unique_lock lock(mutex_);
    float fps[2];
    uint64_t average_latency[2] = { 0, 0 };
    fps[etb] = counter_[etb] / (static_cast<float>(elapsed) / 1000);
    fps[fbd] = counter_[fbd] / (static_cast<float>(elapsed) / 1000);
    average_latency[etb] = total_latency_[etb] / counter_[etb];
    average_latency[fbd] = total_latency_[fbd] / counter_[fbd];

    size_t num = latency_.size();
    uint64_t cycle_latency[2] = { 0, 0 };
    uint64_t cycle_average_latency[2] = { 0, 0 };
    float cycle_fps[2];
    std::for_each(latency_.begin(), latency_.end(), [&](auto & sample) {
      if (sample.second[etb] == 0 || sample.second[fbd] == 0) {
        return;
      }
      uint64_t input_latency = sample.second[etb] - sample.first;
      uint64_t encode_latency = sample.second[fbd] - sample.second[etb];
      if (input_latency > 1000000) {
        RCLCPP_INFO(node_->get_logger(), "DEBUG input latency %lu %lu %lu", input_latency,
            sample.second[etb], sample.first);
      }
      if (encode_latency > 1000000) {
        RCLCPP_INFO(node_->get_logger(), "DEBUG encode latency %lu %lu %lu", encode_latency,
            sample.second[fbd], sample.second[etb]);
      }
      cycle_latency[etb] += input_latency;
      cycle_latency[fbd] += encode_latency;
    });
    cycle_fps[etb] = num / (static_cast<float>(interval_) / 1000);
    cycle_fps[fbd] = num / (static_cast<float>(interval_) / 1000);
    cycle_average_latency[etb] = cycle_latency[etb] / num;
    cycle_average_latency[fbd] = cycle_latency[fbd] / num;
    latency_.clear();
    uint64_t cycle_bitrate[2] = { 0, 0 };
    uint64_t cycle_byte_size[2] = { 0, 0 };
    uint64_t bitrate[2] = { 0, 0 };
    for (size_t i = 0; i < 2; i++) {
      std::for_each(byte_size_[i].begin(), byte_size_[i].end(),
          [&](auto & sample) { cycle_byte_size[i] += sample; });
      cycle_bitrate[i] = cycle_byte_size[i] * 1000 / interval_;
      byte_size_[i].clear();
      bitrate[i] = (total_bitrate_[i] * (elapsed / interval_ - 1) + cycle_bitrate[i]) /
                   (elapsed / interval_);
      total_bitrate_[i] = bitrate[i];
    }

    lock.unlock();
    RCLCPP_INFO(node_->get_logger(),
        "PERF: etb (fps: %.2f/%.2f, latency %lu.%lums/%lu.%lums, bitrate %luKBps/%luKBps cnt %lu) "
        "fbd "
        "(fps: %.2f/%.2f, "
        "latency "
        "%lu.%lums/%lu.%lums, bitrate %luKBps/%luKBps, cnt %lu)",
        cycle_fps[etb], fps[etb], cycle_average_latency[etb] / 1000,
        cycle_average_latency[etb] % 1000, average_latency[etb] / 1000, average_latency[etb] % 1000,
        cycle_bitrate[etb] / 1000, bitrate[etb] / 1000, counter_[etb], cycle_fps[fbd], fps[fbd],
        cycle_average_latency[fbd] / 1000, cycle_average_latency[fbd] % 1000,
        average_latency[fbd] / 1000, average_latency[fbd] % 1000, cycle_bitrate[fbd] / 1000,
        bitrate[fbd] / 1000, counter_[fbd]);
  }

  void queue_etb(timeval timestamp, size_t size = 0)
  {
    if (not thread_.joinable()) {
      thread_ = std::thread([&]() {
        uint64_t count = 0;
        while (true) {
          std::this_thread::sleep_for(std::chrono::milliseconds(interval_));
          count++;
          log_statistic(count * interval_);
          if (thread_exit_) {
            break;
          }
        }
      });
    }
    std::lock_guard lock(mutex_);
    auto now = get_now();
    uint64_t ts = timeval_to_uint64(timestamp);
    total_latency_[etb] += now - ts;
    latency_[ts] = { now, now };
    counter_[etb] += 1;
    byte_size_[etb].push_back(size);
  }

  void queue_fbd(timeval timestamp, size_t size = 0)
  {
    std::lock_guard lock(mutex_);
    auto now = get_now();
    uint64_t ts = timeval_to_uint64(timestamp);
    if (latency_.find(ts) != latency_.end()) {
      total_latency_[fbd] += now - latency_[ts][etb];
      latency_[ts][fbd] = now;
      counter_[fbd] += 1;
      byte_size_[fbd].push_back(size);
    } else {
      RCLCPP_INFO(node_->get_logger(), "fbd unmatched ts %lu", ts);
    }
  }

  [[nodiscard]] uint64_t get_now() const
  {
    auto time = node_->now();
    return time.nanoseconds() / 1000;
  }

  uint32_t interval_;

private:
  std::map<uint64_t, std::array<uint64_t, 2>> latency_;
  std::array<uint64_t, 2> total_latency_;
  std::array<uint64_t, 2> counter_;
  std::array<std::vector<uint64_t>, 2> byte_size_;
  std::array<uint64_t, 2> total_bitrate_;
  std::mutex mutex_;
  std::thread thread_;
  bool thread_exit_ = false;
  std::shared_ptr<rclcpp::Node> node_;
};
}  // namespace video
}  // namespace qrb_ros
#endif  // QRB_ROS_VIDEO__VIDEO_NODE_HPP_
