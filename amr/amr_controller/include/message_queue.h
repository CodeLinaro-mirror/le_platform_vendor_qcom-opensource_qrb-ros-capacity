/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef AMR_CONTROLLER_MESSAGE_QUEUE
#define AMR_CONTROLLER_MESSAGE_QUEUE

#include <mutex>
#include <condition_variable>
#include <queue>
#include <message.h>
#include <memory>

namespace amr_controller
{

class MessageQueue
{

public:

  void push(const Message& msg)
  {
  }

  void wait(Message& msg)
  {

  }

  size_t size()
  {
    return queue_.size();
  }

  void notify()
  {
  }

private:
  std::queue<Message> queue_;
  std::mutex mtx_;
  std::condition_variable cv_;
  bool is_error_ = false;
  bool is_low_power_ = false;
  bool is_init_ = false;
  bool is_release_ = false;

};

}
#endif