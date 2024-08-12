/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "trajectory_cost_function.hpp"

namespace qrb
{
namespace navigation_manager
{

TrajectoryCostFunction::TrajectoryCostFunction() : scale_(1.0) {}

TrajectoryCostFunction::~TrajectoryCostFunction() {}

double TrajectoryCostFunction::get_scale()
{
  return scale_;
}

void TrajectoryCostFunction::set_scale(double scale)
{
  scale_ = scale;
}

std::string TrajectoryCostFunction::get_function_name()
{
  return name_;
}

void TrajectoryCostFunction::set_function_name(std::string name)
{
  name_ = name;
}
}  // namespace navigation_manager
}  // namespace qrb
