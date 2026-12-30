#pragma once

#include "command_validation.hpp"
#include "common.h"

#include <deque>
#include <string>
#include <utility>
#include <vector>

namespace delta_drawing {

// Commands travel as float32 millimetres, so closer points are the same target.
inline constexpr double kSameTargetToleranceMm = 1e-4;

struct DrawStep {
  enum class Kind { kLine, kCircle };

  static DrawStep line(const Point &target_mm) {
    return {Kind::kLine, target_mm, 0.0};
  }
  static DrawStep circle(const Point &center_mm, double radius_mm) {
    return {Kind::kCircle, center_mm, radius_mm};
  }

  Kind kind;
  Point point_mm; // Line target or circle center.
  double radius_mm;
};

inline std::vector<DrawStep> lineSteps(const std::vector<Point> &path) {
  std::vector<DrawStep> steps;
  steps.reserve(path.size());
  for (const auto &point : path) {
    steps.push_back(DrawStep::line(point));
  }
  return steps;
}

// Approach the circle start, draw one revolution, then return.
inline std::vector<DrawStep> circleSteps(const Point &center_mm,
                                         double radius_mm,
                                         const Point &return_point_mm) {
  return {
      DrawStep::line({center_mm.x + radius_mm, center_mm.y, center_mm.z}),
      DrawStep::circle(center_mm, radius_mm),
      DrawStep::line(return_point_mm),
  };
}

// Steps of one drawing and the TCP they lead to. The caller sends the step
// returned by next(), then calls completeStep() once the robot has finished it.
class DrawingSequence {
public:
  bool active() const { return !name_.empty(); }
  const std::string &name() const { return name_; }
  const Point &currentPoint() const { return current_point_mm_; }

  void setCurrentPoint(const Point &point_mm) { current_point_mm_ = point_mm; }

  void begin(std::string name, const std::vector<DrawStep> &steps) {
    name_ = std::move(name);
    steps_.assign(steps.begin(), steps.end());
  }

  // Next step that needs motion, or nullptr when the drawing is complete.
  const DrawStep *next() {
    while (!steps_.empty() && steps_.front().kind == DrawStep::Kind::kLine &&
           delta_robot_validation::pointsNear(current_point_mm_,
                                              steps_.front().point_mm,
                                              kSameTargetToleranceMm)) {
      steps_.pop_front();
    }
    return steps_.empty() ? nullptr : &steps_.front();
  }

  void completeStep() {
    if (steps_.empty()) {
      return;
    }
    // A full circle ends where it started, so only lines move the TCP.
    if (steps_.front().kind == DrawStep::Kind::kLine) {
      current_point_mm_ = steps_.front().point_mm;
    }
    steps_.pop_front();
  }

  void clear() {
    name_.clear();
    steps_.clear();
  }

private:
  std::string name_;
  std::deque<DrawStep> steps_;
  Point current_point_mm_{0.0, 0.0, -375.0};
};

} // namespace delta_drawing
