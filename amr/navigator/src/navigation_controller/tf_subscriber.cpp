/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "navigation_controller/tf_subscriber.hpp"

constexpr char const* node_name = "tf_subscribe";
constexpr char const* topic_name = "tf_topic";

namespace navigator
{
using namespace std::placeholders;
using namespace std::chrono_literals;

TFSubscriber::TFSubscriber(std::shared_ptr<FollowPathActionServer>& follow_path,
                           std::shared_ptr<NavigationActionServer>& navigation)
  : follow_path_server_(follow_path), navigation_server_(navigation)
{
}

TFSubscriber::~TFSubscriber()
{
}

void TFSubscriber::init_subscriber()
{
}

void TFSubscriber::convert_tf_to_pose()
{
}

void TFSubscriber::update_amr_pose()
{
}

}  // namespace navigator