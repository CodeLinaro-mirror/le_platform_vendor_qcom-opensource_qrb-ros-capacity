/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "velocity_space_iterator.hpp"

namespace qrb {
namespace navigation_manager {

VelocitySpaceIterator::VelocitySpaceIterator(double min_vel, double max_vel,
                                             uint32_t number_samples)
    : current_sample_index_(0) {
  if (min_vel == max_vel) {
    velocity_samples_.push_back(min_vel);
  } else {
    number_samples = std::max(2, (int)number_samples);

    // For 3 samples, split distance in 2 parts
    double velocity_step =
        (max_vel - min_vel) / double(std::max(1, int(number_samples - 1)));

    double current_vel;
    double next_vel = min_vel;
    for (uint32_t i = 0; i < (number_samples - 1); ++i) {
      current_vel = next_vel;
      next_vel += velocity_step;
      velocity_samples_.push_back(current_vel);
      // Insert a 0 between the positive and negative samples
      if ((current_vel < 0) && (next_vel > 0)) {
        velocity_samples_.push_back(0.0);
      }
    }
    velocity_samples_.push_back(max_vel);
  }
}

VelocitySpaceIterator::~VelocitySpaceIterator() {}

double VelocitySpaceIterator::get_velocity() {
  return velocity_samples_.at(current_sample_index_);
}

void VelocitySpaceIterator::reset() { current_sample_index_ = 0; }

bool VelocitySpaceIterator::is_finished() {
  return current_sample_index_ >= velocity_samples_.size();
}
} // namespace navigation_manager
} // namespace qrb
