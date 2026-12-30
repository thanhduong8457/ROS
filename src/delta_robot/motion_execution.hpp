#pragma once

#include "cartesian_jog.hpp"
#include "motion_planner.hpp"

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <optional>
#include <utility>
#include <vector>

namespace delta_motion {

using SteadyClock = std::chrono::steady_clock;

// Selects trajectory samples by elapsed time, so timer jitter cannot stretch a
// motion.
class TrajectoryPlayer {
public:
  void start(std::vector<TrajectorySample> samples,
             SteadyClock::time_point now) {
    samples_ = std::move(samples);
    started_at_ = now;
    last_index_ = 0;
  }

  // Latest due sample, or nullptr when it was already returned. The first
  // sample is published by the caller when motion starts.
  const TrajectorySample *nextDue(SteadyClock::time_point now) {
    if (samples_.empty()) {
      return nullptr;
    }
    const double elapsed_s =
        std::chrono::duration<double>(now - started_at_).count();
    const auto first_future =
        std::upper_bound(samples_.begin(), samples_.end(), elapsed_s,
                         [](double elapsed, const TrajectorySample &sample) {
                           return elapsed < sample.time_s;
                         });
    const auto selected = first_future == samples_.begin()
                              ? first_future
                              : std::prev(first_future);
    const auto index =
        static_cast<std::size_t>(std::distance(samples_.begin(), selected));
    if (index == last_index_) {
      return nullptr;
    }
    last_index_ = index;
    return &*selected;
  }

  bool finished() const { return last_index_ + 1U >= samples_.size(); }

  void clear() {
    samples_.clear();
    last_index_ = 0;
  }

private:
  std::vector<TrajectorySample> samples_;
  SteadyClock::time_point started_at_{};
  std::size_t last_index_{0};
};

// One press-and-hold jog, kept alive by repeated refresh() calls.
class JogSession {
public:
  static constexpr auto kCommandTimeout = std::chrono::milliseconds(300);
  static constexpr double kMaximumTickSec = 0.02;

  void start(std::uint8_t command, const Point &unit_direction,
             double speed_mps, SteadyClock::time_point now) {
    command_ = command;
    direction_ = unit_direction;
    requested_speed_mps_ = speed_mps;
    current_speed_mps_ = 0.0;
    last_command_at_ = now;
    last_tick_at_ = now;
  }

  void refresh(double speed_mps, SteadyClock::time_point now) {
    requested_speed_mps_ = speed_mps;
    last_command_at_ = now;
  }

  std::uint8_t command() const { return command_; }

  bool timedOut(SteadyClock::time_point now) const {
    return (now - last_command_at_) > kCommandTimeout;
  }

  // Integrates one tick from the given TCP; empty when no time has passed.
  std::optional<TrajectorySample> advance(const Point &tcp_m,
                                          double max_acceleration_mps2,
                                          SteadyClock::time_point now) {
    const double elapsed_s =
        std::min(std::chrono::duration<double>(now - last_tick_at_).count(),
                 kMaximumTickSec);
    last_tick_at_ = now;
    if (elapsed_s <= 0.0) {
      return std::nullopt;
    }

    const JogStep step =
        advanceJog(tcp_m, direction_, current_speed_mps_, requested_speed_mps_,
                   max_acceleration_mps2, elapsed_s);
    current_speed_mps_ = step.speed_mps;

    TrajectorySample sample;
    sample.position_m = step.position_m;
    sample.velocity_mps = scaled(direction_, step.speed_mps);
    sample.acceleration_mps2 = scaled(direction_, step.acceleration_mps2);
    sample.path_velocity_mps = step.speed_mps;
    sample.path_acceleration_mps2 = step.acceleration_mps2;
    return sample;
  }

private:
  std::uint8_t command_{0};
  Point direction_;
  double requested_speed_mps_{0.0};
  double current_speed_mps_{0.0};
  SteadyClock::time_point last_command_at_{};
  SteadyClock::time_point last_tick_at_{};
};

} // namespace delta_motion
