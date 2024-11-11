/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NAVIGATION_MANAGER_VELOCITY_SPACE_ITERATOR_HPP_
#define NAVIGATION_MANAGER_VELOCITY_SPACE_ITERATOR_HPP_

#include <stdint.h>

#include <vector>

using namespace std;

namespace qrb {
namespace navigation_manager {

/**
 * @class navigation_manager::VelocitySpaceIterator
 * @desc Obtain a uniform sample between the min and max values
 */
class VelocitySpaceIterator {
public:
  /**
   * @desc A constructor for navigation_manager::VelocitySpaceIterator
   */
  VelocitySpaceIterator(double min_vel, double max_vel,
                        uint32_t number_samples);

  /**
   * @desc A destructor for navigation_manager::VelocitySpaceIterator class
   */
  ~VelocitySpaceIterator();

  /**
   * @desc Get the velocity of current sample
   */
  double get_velocity();

  /**
   * @desc Override the ++ operator
   */
  VelocitySpaceIterator &operator++(int) {
    current_sample_index_++;
    return *this;
  }

  /**
   * @desc Reset current samples
   */
  void reset();

  /**
   * @desc Confirm if there are no samples left
   */
  bool is_finished();

private:
  std::vector<double> velocity_samples_;
  uint32_t current_sample_index_;
};
} // namespace navigation_manager
} // namespace qrb
#endif // NAVIGATION_MANAGER_VELOCITY_SPACE_ITERATOR_HPP_
