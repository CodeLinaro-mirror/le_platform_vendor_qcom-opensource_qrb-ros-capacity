/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "twirling_cost_function.hpp"

#include <math.h>

namespace qrb {
namespace navigation_manager {

TwirlingCostFunction::TwirlingCostFunction() {}

TwirlingCostFunction::~TwirlingCostFunction() {}

double TwirlingCostFunction::score_trajectory(Trajectory &traj, bool is_last) {
  return fabs(traj.get_angular_velocity());
}
} // namespace navigation_manager
} // namespace qrb