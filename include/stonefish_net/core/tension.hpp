// Tensión unilateral de la brida. Sin ROS ni Stonefish.
#pragma once

#include <algorithm>
#include <array>

#include <Eigen/Core>

namespace stonefish_net::core
{

inline double tension_magnitude(double excess, double separation_velocity, double stiffness, double damping,
                                double maximum)
{
  if (excess <= 0.0) return 0.0;
  return std::min(std::max(0.0, stiffness * excess + damping * std::max(0.0, separation_velocity)), maximum);
}

// direction apunta de la primera sujeción a la segunda y tiene norma 1.
inline std::array<Eigen::Vector3d, 2> tension_forces(const Eigen::Vector3d& direction, double magnitude)
{
  const Eigen::Vector3d force = direction * magnitude;
  return {force, -force};
}

}  // namespace stonefish_net::core
