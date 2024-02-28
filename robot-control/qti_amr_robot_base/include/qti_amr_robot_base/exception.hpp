// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef ROBOT_BASE__EXCEPTION_HPP_
#define ROBOT_BASE__EXCEPTION_HPP_

#include <functional>
#include <memory>
#include <string>

namespace qti_amr_robot_control
{
namespace robot_base
{
enum ExceptionType
{
  motion,
  charger,
};

class Exception
{
public:
  Exception(ExceptionType type);

  ExceptionType type() const;
  int id() const;
  const std::string& message() const;

  void set_id(int id);
  void set_message(const std::string& message);

private:
  ExceptionType type_;
  int id_;
  std::string message_;
};

}  // namespace robot_base
}  // namespace qti_amr_robot_control

#endif  // ROBOT_BASE__EXCEPTION_HPP_
