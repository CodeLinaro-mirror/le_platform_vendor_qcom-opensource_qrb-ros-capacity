/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NAVIGATOR_ODOM_SUBSCRIBER_HPP_
#define NAVIGATOR_ODOM_SUBSCRIBER_HPP_

#include <memory>
#include <mutex>


namespace navigator
{
/**
 * @class navigator::OdomSubscriber
 * @desc Subscribe the odom data to get the velocity of robot
 * data
 */
class OdomSubscriber
{
public:
  /**
   * @desc A constructor for navigator::OdomSubscriber
   */
  explicit OdomSubscriber();

  /**
   * @desc A destructor for navigator::OdomSubscriber class
   */
  ~OdomSubscriber();

  /**
   * @desc Get the current velocity of robot
   * @param twist velocity in free space broken into its linear and angular parts
   */
  void get_robot_velocity();

private:
  /**
   * @desc Initialize subscriber
   */
  void init_subscriber();

  void odom_callback();

  std::mutex mutex_;
};
}  // namespace navigator
#endif  // NAVIGATOR_ODOM_SUBSCRIBER_HPP_
