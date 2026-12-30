#include "motion_planner.hpp"

#include "command_validation.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace delta_motion {
namespace {

using delta_robot_validation::isFinitePoint;

constexpr double kEpsilon = 1e-9;
constexpr std::size_t kMaxStepCount = 1'000'000;

struct ProfileState {
  double position_m{0.0};
  double velocity_mps{0.0};
  double acceleration_mps2{0.0};
};

struct ProfileTiming {
  bool triangular{false};
  double accel_time_s{0.0};
  double cruise_time_s{0.0};
  double total_time_s{0.0};
  double peak_velocity_mps{0.0};
  double accel_distance_m{0.0};
};

ProfileTiming computeTiming(double distance_m, const MotionLimits &limits) {
  ProfileTiming timing;
  const double accel_time_to_vmax =
      limits.max_velocity_mps / limits.max_acceleration_mps2;
  const double accel_distance = 0.5 * limits.max_acceleration_mps2 *
                                accel_time_to_vmax * accel_time_to_vmax;

  if ((2.0 * accel_distance) >= distance_m) {
    timing.triangular = true;
    timing.accel_time_s = std::sqrt(distance_m / limits.max_acceleration_mps2);
    timing.cruise_time_s = 0.0;
    timing.peak_velocity_mps =
        limits.max_acceleration_mps2 * timing.accel_time_s;
    timing.accel_distance_m = 0.5 * distance_m;
  } else {
    timing.triangular = false;
    timing.accel_time_s = accel_time_to_vmax;
    timing.cruise_time_s =
        (distance_m - 2.0 * accel_distance) / limits.max_velocity_mps;
    timing.peak_velocity_mps = limits.max_velocity_mps;
    timing.accel_distance_m = accel_distance;
  }

  timing.total_time_s = (2.0 * timing.accel_time_s) + timing.cruise_time_s;
  return timing;
}

ProfileState sampleProfile(double t, double distance_m,
                           const MotionLimits &limits,
                           const ProfileTiming &timing) {
  ProfileState state;
  const double accel_end = timing.accel_time_s;
  const double cruise_end = timing.accel_time_s + timing.cruise_time_s;

  if (t <= accel_end) {
    state.position_m = 0.5 * limits.max_acceleration_mps2 * t * t;
    state.velocity_mps = limits.max_acceleration_mps2 * t;
    state.acceleration_mps2 = limits.max_acceleration_mps2;
    return state;
  }

  if (t <= cruise_end) {
    const double cruise_t = t - timing.accel_time_s;
    state.position_m =
        timing.accel_distance_m + timing.peak_velocity_mps * cruise_t;
    state.velocity_mps = timing.peak_velocity_mps;
    state.acceleration_mps2 = 0.0;
    return state;
  }

  const double decel_t = t - cruise_end;
  state.position_m = timing.accel_distance_m +
                     timing.peak_velocity_mps * timing.cruise_time_s +
                     timing.peak_velocity_mps * decel_t -
                     0.5 * limits.max_acceleration_mps2 * decel_t * decel_t;
  state.velocity_mps =
      timing.peak_velocity_mps - limits.max_acceleration_mps2 * decel_t;
  state.acceleration_mps2 = -limits.max_acceleration_mps2;

  if (t >= timing.total_time_s) {
    state.position_m = distance_m;
    state.velocity_mps = 0.0;
    state.acceleration_mps2 = 0.0;
  }
  return state;
}

bool validateRequest(const MotionLimits &limits, double sample_period_s,
                     std::string &error) {
  if (!std::isfinite(sample_period_s) || sample_period_s <= 0.0) {
    error = "Sample period must be positive";
    return false;
  }
  if (!std::isfinite(limits.max_velocity_mps) ||
      !std::isfinite(limits.max_acceleration_mps2) ||
      limits.max_velocity_mps <= 0.0 || limits.max_acceleration_mps2 <= 0.0) {
    error = "Velocity and acceleration limits must be positive";
    return false;
  }
  return true;
}

bool computeStepCount(double duration_s, double sample_period_s,
                      std::size_t &step_count, std::string &error) {
  if (!std::isfinite(duration_s)) {
    error = "Trajectory duration is not finite";
    return false;
  }

  const double requested_steps = std::ceil(duration_s / sample_period_s);
  if (!std::isfinite(requested_steps) ||
      requested_steps > static_cast<double>(kMaxStepCount)) {
    error = "Trajectory requires too many samples";
    return false;
  }

  step_count = static_cast<std::size_t>(requested_steps);
  return true;
}

// Samples the speed profile over a path. `place` fills the Cartesian fields of
// a sample from its path state; the last sample ends at rest exactly on end_m.
template <typename PlaceSample>
PlanResult samplePath(double length_m, const MotionLimits &limits,
                      double sample_period_s, const Point &end_m,
                      PlaceSample place) {
  PlanResult result;
  const ProfileTiming timing = computeTiming(length_m, limits);
  result.duration_s = timing.total_time_s;
  result.triangular = timing.triangular;

  std::size_t step_count = 0;
  if (!computeStepCount(timing.total_time_s, sample_period_s, step_count,
                        result.error)) {
    return result;
  }
  result.samples.reserve(step_count + 1U);

  for (std::size_t i = 0; i <= step_count; ++i) {
    TrajectorySample sample;
    sample.time_s =
        std::min(static_cast<double>(i) * sample_period_s, timing.total_time_s);
    const ProfileState profile =
        sampleProfile(sample.time_s, length_m, limits, timing);
    sample.path_position_m = profile.position_m;
    sample.path_velocity_mps = profile.velocity_mps;
    sample.path_acceleration_mps2 = profile.acceleration_mps2;
    place(profile, sample);
    result.samples.push_back(sample);
  }

  TrajectorySample last;
  last.time_s = timing.total_time_s;
  last.position_m = end_m;
  last.path_position_m = length_m;
  result.samples.back() = last;
  result.ok = true;
  return result;
}

} // namespace

PlanResult CartesianTrajectoryGenerator::planLine(
    const Point &start_m, const Point &target_m, const MotionLimits &limits,
    double sample_period_s) const {
  PlanResult result;
  if (!isFinitePoint(start_m) || !isFinitePoint(target_m)) {
    result.error = "Start and target coordinates must be finite";
    return result;
  }
  if (!validateRequest(limits, sample_period_s, result.error)) {
    return result;
  }

  const double dx = target_m.x - start_m.x;
  const double dy = target_m.y - start_m.y;
  const double dz = target_m.z - start_m.z;
  const double distance_m = std::sqrt(dx * dx + dy * dy + dz * dz);
  if (distance_m <= kEpsilon) {
    result.error = "Start and target are identical";
    return result;
  }

  const Point unit{dx / distance_m, dy / distance_m, dz / distance_m};
  return samplePath(distance_m, limits, sample_period_s, target_m,
                    [&](const ProfileState &profile, TrajectorySample &sample) {
                      sample.position_m = {
                          start_m.x + unit.x * profile.position_m,
                          start_m.y + unit.y * profile.position_m,
                          start_m.z + unit.z * profile.position_m,
                      };
                      sample.velocity_mps = scaled(unit, profile.velocity_mps);
                      sample.acceleration_mps2 =
                          scaled(unit, profile.acceleration_mps2);
                    });
}

PlanResult CartesianTrajectoryGenerator::planCircle(
    const Point &center_m, double radius_m, bool clockwise,
    const MotionLimits &limits, double sample_period_s) const {
  PlanResult result;
  if (!isFinitePoint(center_m)) {
    result.error = "Circle center coordinates must be finite";
    return result;
  }
  if (!std::isfinite(radius_m) || radius_m <= kEpsilon) {
    result.error = "Circle radius must be positive";
    return result;
  }
  if (!validateRequest(limits, sample_period_s, result.error)) {
    return result;
  }

  // Split the limit between tangential and centripetal acceleration so that
  // their vector sum stays within it.
  const double component_acceleration_limit =
      limits.max_acceleration_mps2 / std::sqrt(2.0);
  const double curvature_velocity_limit =
      std::sqrt(component_acceleration_limit * radius_m);
  const MotionLimits circle_limits{
      std::min(limits.max_velocity_mps, curvature_velocity_limit),
      component_acceleration_limit,
  };

  constexpr double kTwoPi = 6.28318530717958647692;
  const double direction = clockwise ? -1.0 : 1.0;
  const Point start_m{center_m.x + radius_m, center_m.y, center_m.z};
  return samplePath(
      kTwoPi * radius_m, circle_limits, sample_period_s, start_m,
      [&](const ProfileState &profile, TrajectorySample &sample) {
        const double angle = direction * profile.position_m / radius_m;
        const double cosine = std::cos(angle);
        const double sine = std::sin(angle);
        const Point radial{cosine, sine, 0.0};
        const Point tangent{-direction * sine, direction * cosine, 0.0};
        const double centripetal_acceleration =
            profile.velocity_mps * profile.velocity_mps / radius_m;

        sample.position_m = {
            center_m.x + radius_m * radial.x,
            center_m.y + radius_m * radial.y,
            center_m.z,
        };
        sample.velocity_mps = scaled(tangent, profile.velocity_mps);
        sample.acceleration_mps2 = {
            tangent.x * profile.acceleration_mps2 -
                radial.x * centripetal_acceleration,
            tangent.y * profile.acceleration_mps2 -
                radial.y * centripetal_acceleration,
            0.0,
        };
      });
}

} // namespace delta_motion
