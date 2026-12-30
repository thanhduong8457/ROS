#pragma once

#include "command_validation.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <vector>

namespace delta_drawing {

// Visits the first corner_count corners shifted down by z_offset_mm, closes the
// outline, then goes to return_point. Empty when an argument is invalid.
inline std::vector<Point> closedPath(const std::array<Point, 4> &corners,
                                     std::size_t corner_count,
                                     double z_offset_mm,
                                     const Point &return_point) {
  if (corner_count == 0 || corner_count > corners.size() ||
      !std::isfinite(z_offset_mm) || z_offset_mm < 0.0 ||
      !delta_robot_validation::isFinitePoint(return_point) ||
      !std::all_of(corners.begin(), corners.end(),
                   delta_robot_validation::isFinitePoint)) {
    return {};
  }

  std::vector<Point> path;
  path.reserve(corner_count + 2U);
  for (std::size_t i = 0; i < corner_count; ++i) {
    path.emplace_back(corners[i].x, corners[i].y, corners[i].z - z_offset_mm);
  }
  path.push_back(path.front());
  path.push_back(return_point);
  return path;
}

inline std::vector<Point> rectanglePath(const std::array<Point, 4> &corners,
                                        double z_offset_mm,
                                        const Point &return_point) {
  return closedPath(corners, 4, z_offset_mm, return_point);
}

inline std::vector<Point> trianglePath(const std::array<Point, 4> &corners,
                                       double z_offset_mm,
                                       const Point &return_point) {
  return closedPath(corners, 3, z_offset_mm, return_point);
}

} // namespace delta_drawing
