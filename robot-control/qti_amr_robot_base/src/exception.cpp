// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "qti_amr_robot_base/exception.hpp"

#include <utility>

namespace qti_amr_robot_control
{
namespace robot_base
{
Exception::Exception(ExceptionType type) : type_(type) {}

ExceptionType Exception::type() const
{
  return type_;
}

const std::string& Exception::message() const
{
  return message_;
}

int Exception::id() const
{
  return id_;
}

void Exception::set_id(int id)
{
  id_ = id;
}

void Exception::set_message(const std::string& message)
{
  message_ = message;
}

}  // namespace robot_base
}  // namespace qti_amr_robot_control
