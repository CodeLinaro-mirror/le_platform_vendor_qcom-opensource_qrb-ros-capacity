// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_MOTION_MANAGER__MESSAGE_QUEUE_HPP_
#define QRB_MOTION_MANAGER__MESSAGE_QUEUE_HPP_

#include <condition_variable>
#include <memory>
#include <mutex>
#include <queue>
#include <string>

#include "qrb_motion_manager/common/common.hpp"
#include "qrb_motion_manager/motion_machine/message.hpp"

namespace qrb
{
namespace motion_manager
{

class MessageQueue
{
public:
  void push(const Message & msg)
  {
    std::unique_lock<std::mutex> lck(mtx_);
    queue_.push(msg);
    cv_.notify_one();
  }

  void wait(Message & msg)
  {
    std::unique_lock<std::mutex> lck(mtx_);
    if (!queue_.size()) {
      cv_.wait(lck);
    }
    msg = queue_.front();
    queue_.pop();
  }

  size_t size()
  {
    std::unique_lock<std::mutex> lck(mtx_);
    return queue_.size();
  }

  void notify()
  {
    std::unique_lock<std::mutex> lck(mtx_);
    Message msg;
    msg.type = 0;
    queue_.push(msg);
    cv_.notify_one();
  }

private:
  std::queue<Message> queue_;
  std::mutex mtx_;
  std::condition_variable cv_;
};

}  // namespace motion_manager
}  // namespace qrb

#endif  // QRB_MOTION_MANAGER__MESSAGE_QUEUE_HPP_