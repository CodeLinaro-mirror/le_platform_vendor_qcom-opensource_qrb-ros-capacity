/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "velocity_space_iterator.hpp"

namespace navigator
{
VelocitySpaceIterator::VelocitySpaceIterator(double min_vel, double max_vel,
                                             uint32_t number_samples)
  : current_sample_index_(0)
{
}

VelocitySpaceIterator::~VelocitySpaceIterator()
{
}

double VelocitySpaceIterator::get_velocity()
{
  return 0;
}

void VelocitySpaceIterator::reset()
{
}

bool VelocitySpaceIterator::is_finished()
{
  return true;
}
}  // namespace navigator
