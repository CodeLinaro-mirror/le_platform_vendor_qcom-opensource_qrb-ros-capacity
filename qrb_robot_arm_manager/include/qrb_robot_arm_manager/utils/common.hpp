// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_ARM_MANAGER__COMMON_HPP_
#define QRB_ARM_MANAGER__COMMON_HPP_

#include <array>
#include <stdint.h>

namespace qrb
{
namespace arm_manager
{
constexpr const char* default_data_path = "/.robot_arm_service_data";

struct ActionUuid
{
  std::array<uint8_t, 16> uuid;
};

#define ACTION_UUID_EQUAL(uuid1, uuid2)                                                            \
  (std::equal((uuid1).uuid.begin(), (uuid1).uuid.end(), (uuid2).uuid.begin()))

}  // namespace arm_manager
}  // namespace qrb
#endif  // QRB_ARM_MANAGER__COMMON_HPP_