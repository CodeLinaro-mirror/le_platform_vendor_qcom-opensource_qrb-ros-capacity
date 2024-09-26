// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_ARM_MANAGER__TRANSFORM_HELPER_HPP_
#define QRB_ARM_MANAGER__TRANSFORM_HELPER_HPP_

#include <array>
#include "Eigen/Core"

namespace qrb
{
namespace arm_manager
{
enum SingleRotation
{
  R_X,
  R_Y,
  R_Z,
};
enum CombiRotation
{
  R_ZYX
};
class TransformHelper
{
public:
  bool euler_angle2rotation_matrix(SingleRotation type, const double& angle,
                                   Eigen::Matrix3d& rotation_matrix);
  bool euler_angle2rotation_matrix(CombiRotation type, const std::array<double, 3>& angle,
                                   Eigen::Matrix3d& rotation_matrix);
  bool rotation_matrix2euler_angle(SingleRotation type, const Eigen::Matrix3d& matrix,
                                   double& angle);
  bool rotation_matrix2euler_angle(CombiRotation type, const Eigen::Matrix3d& matrix,
                                   std::array<double, 3>& angle);
  void rotation_matrix2quaternion(const Eigen::Matrix3d& matrix, std::array<double, 4>& value);
  void quaternion2rotation_matrix(Eigen::Matrix3d& matrix, const std::array<double, 4>& value);
};

}  // namespace arm_manager
}  // namespace qrb

#endif  // QRB_ARM_MANAGER__TRANSFORM_HELPER_HPP_