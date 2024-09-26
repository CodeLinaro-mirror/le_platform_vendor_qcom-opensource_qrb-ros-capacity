// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "pose_compensation/transform_helper.hpp"
#include "Eigen/Geometry"

namespace qrb
{
namespace arm_manager
{
bool TransformHelper::euler_angle2rotation_matrix(SingleRotation type, const double& angle,
                                                  Eigen::Matrix3d& rotation_matrix)
{
  switch (type) {
    case SingleRotation::R_X:
      rotation_matrix << 1, 0, 0, 0, std::cos(angle), -std::sin(angle), 0, std::sin(angle),
          std::cos(angle);
      break;
    case SingleRotation::R_Y:
      rotation_matrix << std::cos(angle), 0, std::sin(angle), 0, 1, 0, -std::sin(angle), 0,
          std::cos(angle);
      break;
    case SingleRotation::R_Z:
      rotation_matrix << std::cos(angle), -std::sin(angle), 0, std::sin(angle), std::cos(angle), 0,
          0, 0, 1;
      break;
    default:
      return false;
  }
  return true;
}

// angle[0]: R_X; angle[1]: R_Y; angle[2]: R_Z;
bool TransformHelper::euler_angle2rotation_matrix(CombiRotation type,
                                                  const std::array<double, 3>& angle,
                                                  Eigen::Matrix3d& rotation_matrix)
{
  Eigen::Matrix3d rotaion_R_X;
  if (euler_angle2rotation_matrix(SingleRotation::R_X, angle[0], rotaion_R_X)) {
    return false;
  }
  Eigen::Matrix3d rotaion_R_Y;
  if (euler_angle2rotation_matrix(SingleRotation::R_Y, angle[1], rotaion_R_Y)) {
    return false;
  }
  Eigen::Matrix3d rotaion_R_Z;
  if (euler_angle2rotation_matrix(SingleRotation::R_X, angle[2], rotaion_R_Z)) {
    return false;
  }

  switch (type) {
    case CombiRotation::R_ZYX:
      rotation_matrix = rotaion_R_Z * rotaion_R_Y * rotaion_R_X;
      break;
    default:
      return false;
      break;
  }
  return true;
}

bool TransformHelper::rotation_matrix2euler_angle(SingleRotation type,
                                                  const Eigen::Matrix3d& rotation_matrix,
                                                  double& angle)
{
  switch (type) {
    case SingleRotation::R_X:
      angle = std::atan2(rotation_matrix(2, 1), rotation_matrix(2, 2));
      break;
    case SingleRotation::R_Y:
      angle = std::atan2(rotation_matrix(0, 2), rotation_matrix(0, 0));
      break;
    case SingleRotation::R_Z:
      angle = std::atan2(rotation_matrix(1, 0), rotation_matrix(0, 0));
      break;
    default:
      return false;
  }
  return true;
}

// angle[0]: R_X; angle[1]: R_Y; angle[2]: R_Z;
bool TransformHelper::rotation_matrix2euler_angle(CombiRotation type,
                                                  const Eigen::Matrix3d& rotation_matrix,
                                                  std::array<double, 3>& angle)
{
  double epsilon = 1e-12;
  switch (type) {
    case CombiRotation::R_ZYX:
      angle[1] = std::atan2(-rotation_matrix(2, 0), std::sqrt(std::pow(rotation_matrix(0, 0), 2) +
                                                              std::pow(rotation_matrix(1, 0), 2)));
      if (fabs(angle[1]) > (M_PI_2 - epsilon)) {
        angle[0] = std::atan2(-rotation_matrix(0, 1), rotation_matrix(1, 1));
        angle[2] = 0.0;
      } else {
        angle[2] = std::atan2(rotation_matrix(2, 1), rotation_matrix(2, 2));
        angle[0] = std::atan2(rotation_matrix(1, 0), rotation_matrix(0, 0));
      }
      break;
    default:
      return false;
  }
  return true;
}

// value[0]: x; value[1]: y; value[2]: z; value[3]: w;
void TransformHelper::rotation_matrix2quaternion(const Eigen::Matrix3d& matrix,
                                                 std::array<double, 4>& value)
{
  Eigen::Quaterniond quaternion(matrix);
  quaternion.normalize();
  value[0] = quaternion.x();
  value[1] = quaternion.y();
  value[2] = quaternion.z();
  value[3] = quaternion.w();
}

// value[0]: x; value[1]: y; value[2]: z; value[3]: w;
void TransformHelper::quaternion2rotation_matrix(Eigen::Matrix3d& matrix,
                                                 const std::array<double, 4>& value)
{
  Eigen::Quaterniond quaternion = { value[3], value[0], value[1], value[2] };
  quaternion.normalize();
  matrix = quaternion.toRotationMatrix();
}

}  // namespace arm_manager
}  // namespace qrb