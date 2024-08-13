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
#define UUID_SIZE 16
struct ActionUuid
{
  std::array<uint8_t, UUID_SIZE> uuid;
};
}  // namespace arm_manager
}  // namespace qrb
#endif  // QRB_ARM_MANAGER__COMMON_HPP_