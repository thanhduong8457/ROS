#pragma once

#include "common.h"

#include <string>
#include <vector>

namespace delta_motion {

struct MotionLimits {
  double max_velocity_mps{1.5};
  double max_acceleration_mps2{200.0};
};

struct TrajectorySample {
  double time_s{0.0};
  Point position_m;
  Point velocity_mps;
  Point acceleration_mps2;
  double path_position_m{0.0};
  double path_velocity_mps{0.0};
  double path_acceleration_mps2{0.0};
};

struct PlanResult {
  bool ok{false};
  std::string error;
  double duration_s{0.0};
  bool triangular{false};
  std::vector<TrajectorySample> samples;
};

// Plans time-stamped Cartesian samples with a trapezoidal or triangular speed
// profile. All values are SI units.
class CartesianTrajectoryGenerator {
public:
  PlanResult planLine(const Point &start_m, const Point &target_m,
                      const MotionLimits &limits, double sample_period_s) const;

  // One full revolution that starts and ends at center + (radius, 0, 0).
  PlanResult planCircle(const Point &center_m, double radius_m, bool clockwise,
                        const MotionLimits &limits,
                        double sample_period_s) const;
};

} // namespace delta_motion
