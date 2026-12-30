#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/string.hpp"

#include "command_validation.hpp"
#include "delta_robot.h"
#include "joint_state_config.hpp"
#include "motion_execution.hpp"
#include "motion_planner.hpp"
#include "motion_status.hpp"
#include "my_delta_robot/msg/cartesian_jog.hpp"
#include "my_delta_robot/msg/circle_xyz.hpp"
#include "my_delta_robot/msg/linear_speed_xyz.hpp"
#include "my_delta_robot/msg/vmax_amax.hpp"

namespace {

using delta_motion::SteadyClock;

constexpr auto kMotionTick = std::chrono::milliseconds(1);
constexpr auto kIdleStatePublishPeriod = std::chrono::milliseconds(200);
constexpr double kMotionSamplePeriodSec = 0.001;
constexpr double kDefaultVelocityMmS = 5000.0;
constexpr double kDefaultAccelerationMmS2 = 100.0;
constexpr double kDeclaredStartToleranceM = 1e-4;
constexpr double kCircleStartToleranceM = 1e-6;

static_assert(DeltaRobot::kJointCount == delta_robot_config::kNumJoints);

Point millimetresToMetres(const Point &point_mm) {
  return scaled(point_mm, mmtm);
}

Point metresToMillimetres(const Point &point_m) {
  return scaled(point_m, mtmm);
}

struct JogDirection {
  Point unit;
  const char *name;
};

std::optional<JogDirection> decodeJogDirection(std::uint8_t command) {
  using my_delta_robot::msg::CartesianJog;
  switch (command) {
  case CartesianJog::FORWARD:
    return JogDirection{{0.0, 1.0, 0.0}, "forward (+Y)"};
  case CartesianJog::BACK:
    return JogDirection{{0.0, -1.0, 0.0}, "back (-Y)"};
  case CartesianJog::LEFT:
    return JogDirection{{-1.0, 0.0, 0.0}, "left (-X)"};
  case CartesianJog::RIGHT:
    return JogDirection{{1.0, 0.0, 0.0}, "right (+X)"};
  case CartesianJog::UP:
    return JogDirection{{0.0, 0.0, 1.0}, "up (+Z)"};
  case CartesianJog::DOWN:
    return JogDirection{{0.0, 0.0, -1.0}, "down (-Z)"};
  default:
    return std::nullopt;
  }
}

} // namespace

// Owns the TCP: validates commands, executes one motion at a time, and
// publishes joint states and motion status.
class MainNode : public rclcpp::Node {
public:
  MainNode() : Node("main_node") {
    RCLCPP_INFO(get_logger(), "main_node started");

    const double max_velocity_mm_s =
        declare_parameter<double>("max_velocity_mm_s", kDefaultVelocityMmS);
    const double max_acceleration_mm_s2 = declare_parameter<double>(
        "max_acceleration_mm_s2", kDefaultAccelerationMmS2);
    const std::string parameter_error =
        delta_robot_validation::validateMotionLimits(max_velocity_mm_s,
                                                     max_acceleration_mm_s2);
    if (!parameter_error.empty()) {
      throw std::invalid_argument("Invalid motion-limit parameters: " +
                                  parameter_error);
    }
    motion_limits_ = {max_velocity_mm_s * mmtm, max_acceleration_mm_s2 * mmtm};
    RCLCPP_INFO(get_logger(),
                "Motion limits configured: vmax=%.1f mm/s, amax=%.1f mm/s^2",
                max_velocity_mm_s, max_acceleration_mm_s2);

    segment_subscription_ =
        create_subscription<my_delta_robot::msg::LinearSpeedXYZ>(
            "input_ls_final", 10,
            std::bind(&MainNode::onSegmentCommand, this,
                      std::placeholders::_1));
    jog_subscription_ = create_subscription<my_delta_robot::msg::CartesianJog>(
        "input_cartesian_jog", 10,
        std::bind(&MainNode::onJogCommand, this, std::placeholders::_1));
    circle_subscription_ = create_subscription<my_delta_robot::msg::CircleXYZ>(
        "input_circle", 10,
        std::bind(&MainNode::onCircleCommand, this, std::placeholders::_1));
    motion_limits_subscription_ =
        create_subscription<my_delta_robot::msg::VmaxAmax>(
            "set_vmax_amax", 10,
            std::bind(&MainNode::onMotionLimitsCommand, this,
                      std::placeholders::_1));

    joint_states_publisher_ =
        create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);
    status_publisher_ =
        create_publisher<std_msgs::msg::String>("status_delta", 10);
    profile_publisher_ =
        create_publisher<my_delta_robot::msg::VmaxAmax>("v_a_out", 10);

    joint_state_.header.frame_id = "base_link";
    joint_state_.name = delta_robot_config::kJointNames;
    joint_state_.position.resize(delta_robot_config::kNumJoints, 0.0);
    if (!setJointStateFromTcp(current_tcp_m_)) {
      throw std::runtime_error("Failed to initialize delta robot home pose");
    }

    publishCurrentJointState();
    motion_timer_ = create_wall_timer(
        kMotionTick, std::bind(&MainNode::onMotionTimer, this));
    idle_state_timer_ = create_wall_timer(
        kIdleStatePublishPeriod, std::bind(&MainNode::onIdleStateTimer, this));
  }

private:
  enum class MotionMode { kIdle, kTrajectory, kJog };

  bool calculateJointPositions(const Point &tcp_m,
                               DeltaRobot::JointPositions &positions,
                               std::string &error) const {
    const auto ik = robot_.inverseChecked(tcp_m);
    if (!ik.ok) {
      error = ik.error;
      return false;
    }
    if (!robot_.createJointStatePositions(tcp_m, ik.theta, positions) ||
        !delta_robot_validation::areFinite(positions)) {
      error = "Joint-state mapping produced invalid values";
      return false;
    }
    return true;
  }

  // Moves the model to tcp_m, or leaves it unchanged when unreachable.
  bool setJointStateFromTcp(const Point &tcp_m) {
    DeltaRobot::JointPositions positions{};
    std::string error;
    if (!calculateJointPositions(tcp_m, positions, error)) {
      RCLCPP_ERROR(get_logger(), "Cannot map TCP to joints: %s", error.c_str());
      return false;
    }

    std::copy(positions.begin(), positions.end(),
              joint_state_.position.begin());
    current_tcp_m_ = tcp_m;
    return true;
  }

  void publishCurrentJointState() {
    joint_state_.header.stamp = now();
    joint_states_publisher_->publish(joint_state_);
  }

  void onIdleStateTimer() {
    if (mode_ == MotionMode::kIdle) {
      publishCurrentJointState();
    }
  }

  void
  onSegmentCommand(const my_delta_robot::msg::LinearSpeedXYZ::SharedPtr msg) {
    const Point declared_start_mm(msg->xo, msg->yo, msg->zo);
    const Point target_mm(msg->xf, msg->yf, msg->zf);
    const std::string description = delta_status::describeLine(
        metresToMillimetres(current_tcp_m_), target_mm);
    if (mode_ != MotionMode::kIdle) {
      publishRejection(description);
      return;
    }
    if (!delta_robot_validation::isFinitePoint(target_mm)) {
      publishFailure("Segment target coordinates must be finite");
      return;
    }

    if (!delta_robot_validation::isFinitePoint(declared_start_mm)) {
      RCLCPP_WARN(get_logger(),
                  "Ignoring non-finite declared segment start; main_node owns "
                  "the authoritative TCP state");
    } else {
      const Point declared_start_m = millimetresToMetres(declared_start_mm);
      if (!delta_robot_validation::pointsNear(declared_start_m, current_tcp_m_,
                                              kDeclaredStartToleranceM)) {
        const Point current_mm = metresToMillimetres(current_tcp_m_);
        RCLCPP_WARN(
            get_logger(),
            "Ignoring stale declared segment start (%.3f, %.3f, %.3f) mm; "
            "using current TCP (%.3f, %.3f, %.3f) mm",
            declared_start_mm.x, declared_start_mm.y, declared_start_mm.z,
            current_mm.x, current_mm.y, current_mm.z);
      }
    }

    startPlan(planner_.planLine(current_tcp_m_, millimetresToMetres(target_mm),
                                motion_limits_, kMotionSamplePeriodSec),
              description);
  }

  void onJogCommand(const my_delta_robot::msg::CartesianJog::SharedPtr msg) {
    if (msg->command == my_delta_robot::msg::CartesianJog::STOP) {
      stopActiveJog("button released");
      return;
    }

    const auto direction = decodeJogDirection(msg->command);
    const std::string description =
        std::string("jog ") + (direction ? direction->name : "unknown") +
        " at " + std::to_string(static_cast<double>(msg->speed_mm_s)) + " mm/s";
    // Check for another active motion before validating: a FAILED status would
    // be mistaken for a failure of that motion.
    const bool refreshes_active_jog =
        mode_ == MotionMode::kJog && msg->command == jog_.command();
    if (mode_ != MotionMode::kIdle && !refreshes_active_jog) {
      publishRejection(description);
      return;
    }

    if (!direction) {
      publishFailure("Unknown Cartesian jog direction");
      return;
    }
    const double speed_mps = static_cast<double>(msg->speed_mm_s) * mmtm;
    if (!std::isfinite(speed_mps) || speed_mps <= 0.0) {
      publishFailure("Cartesian jog speed must be finite and positive");
      return;
    }
    if (speed_mps > motion_limits_.max_velocity_mps) {
      publishFailure("Cartesian jog speed exceeds the configured velocity "
                     "limit");
      return;
    }

    if (refreshes_active_jog) {
      jog_.refresh(speed_mps, SteadyClock::now());
      return;
    }

    jog_.start(msg->command, direction->unit, speed_mps, SteadyClock::now());
    active_motion_description_ = description;
    mode_ = MotionMode::kJog;
    RCLCPP_INFO(get_logger(), "Started %s", active_motion_description_.c_str());
  }

  void onCircleCommand(const my_delta_robot::msg::CircleXYZ::SharedPtr msg) {
    const Point center_mm(msg->center_x, msg->center_y, msg->center_z);
    const std::string description =
        delta_status::describeCircle(center_mm, msg->radius);
    if (mode_ != MotionMode::kIdle) {
      publishRejection(description);
      return;
    }
    if (!delta_robot_validation::isFinitePoint(center_mm) ||
        !std::isfinite(msg->radius) || msg->radius <= 0.0) {
      publishFailure(
          "Circle center and radius must be finite and radius positive");
      return;
    }

    const Point center_m = millimetresToMetres(center_mm);
    const double radius_m = msg->radius * mmtm;
    const Point circle_start_m{center_m.x + radius_m, center_m.y, center_m.z};
    if (!delta_robot_validation::pointsNear(current_tcp_m_, circle_start_m,
                                            kCircleStartToleranceM)) {
      publishFailure(
          "Circle requires TCP at its start point; current=" +
          delta_status::formatPoint(metresToMillimetres(current_tcp_m_)) +
          " mm, required=" +
          delta_status::formatPoint(metresToMillimetres(circle_start_m)) +
          " mm");
      return;
    }

    startPlan(planner_.planCircle(center_m, radius_m, msg->clockwise,
                                  motion_limits_, kMotionSamplePeriodSec),
              description);
  }

  void
  onMotionLimitsCommand(const my_delta_robot::msg::VmaxAmax::SharedPtr msg) {
    const std::string error =
        delta_robot_validation::validateMotionLimits(msg->vmax, msg->amax);
    if (!error.empty()) {
      RCLCPP_ERROR(get_logger(), "Motion limits rejected: %s", error.c_str());
      return;
    }

    motion_limits_ = {msg->vmax * mmtm, msg->amax * mmtm};
    RCLCPP_INFO(get_logger(),
                "Motion limits updated: vmax=%.1f mm/s, amax=%.1f mm/s^2",
                msg->vmax, msg->amax);
  }

  // Starts a plan only when every sample is reachable.
  void startPlan(delta_motion::PlanResult plan,
                 const std::string &description) {
    if (!plan.ok) {
      publishFailure("Trajectory rejected: " + plan.error);
      return;
    }
    if (plan.samples.empty()) {
      publishFailure("Trajectory rejected: planner returned no samples");
      return;
    }

    for (const auto &sample : plan.samples) {
      DeltaRobot::JointPositions positions{};
      std::string error;
      if (!calculateJointPositions(sample.position_m, positions, error)) {
        publishFailure("Trajectory rejected at t=" +
                       std::to_string(sample.time_s) + " s: " + error);
        return;
      }
    }

    const auto sample_count = plan.samples.size();
    if (!publishSample(plan.samples.front())) {
      publishFailure("Unable to publish first trajectory sample");
      return;
    }
    trajectory_.start(std::move(plan.samples), SteadyClock::now());
    active_motion_description_ = description;
    mode_ = MotionMode::kTrajectory;

    RCLCPP_INFO(get_logger(), "Started %s: %zu samples, %.4f s",
                active_motion_description_.c_str(), sample_count,
                plan.duration_s);
  }

  void onMotionTimer() {
    switch (mode_) {
    case MotionMode::kIdle:
      return;
    case MotionMode::kTrajectory:
      updateActiveTrajectory();
      return;
    case MotionMode::kJog:
      updateActiveJog();
      return;
    }
  }

  void updateActiveTrajectory() {
    const auto *sample = trajectory_.nextDue(SteadyClock::now());
    if (sample == nullptr) {
      return;
    }
    if (!publishSample(*sample)) {
      publishFailure("Joint mapping failed during motion");
      stopMotion();
      return;
    }
    if (trajectory_.finished()) {
      publishSuccess();
      stopMotion();
    }
  }

  void updateActiveJog() {
    const auto now = SteadyClock::now();
    if (jog_.timedOut(now)) {
      publishFailure(
          "Cartesian jog stopped because the UI heartbeat timed out");
      publishProfile(0.0, 0.0);
      stopMotion();
      return;
    }

    const auto sample =
        jog_.advance(current_tcp_m_, motion_limits_.max_acceleration_mps2, now);
    if (sample && !publishSample(*sample)) {
      publishFailure("Cartesian jog stopped at the workspace boundary");
      publishProfile(0.0, 0.0);
      stopMotion();
    }
  }

  void stopActiveJog(const std::string &reason) {
    if (mode_ != MotionMode::kJog) {
      return;
    }
    active_motion_description_ +=
        " stopped (" + reason + ") at " +
        delta_status::formatPoint(metresToMillimetres(current_tcp_m_)) + " mm";
    publishProfile(0.0, 0.0);
    publishSuccess();
    stopMotion();
  }

  bool publishSample(const delta_motion::TrajectorySample &sample) {
    if (!setJointStateFromTcp(sample.position_m)) {
      return false;
    }
    publishCurrentJointState();
    publishProfile(sample.path_velocity_mps, sample.path_acceleration_mps2);
    return true;
  }

  void publishProfile(double velocity_mps, double acceleration_mps2) {
    my_delta_robot::msg::VmaxAmax profile;
    profile.vmax = velocity_mps * mtmm;
    profile.amax = acceleration_mps2 * mtmm;
    profile_publisher_->publish(profile);
  }

  void publishSuccess() {
    publishStatus(delta_status::done(active_motion_description_));
  }

  void publishFailure(const std::string &reason) {
    RCLCPP_ERROR(get_logger(), "%s", reason.c_str());
    publishStatus(delta_status::failed(reason));
  }

  void publishRejection(const std::string &command) {
    const std::string status = delta_status::rejected(command);
    RCLCPP_WARN(get_logger(), "%s", status.c_str());
    publishStatus(status);
  }

  void publishStatus(const std::string &text) {
    std_msgs::msg::String status;
    status.data = text;
    status_publisher_->publish(status);
  }

  void stopMotion() {
    mode_ = MotionMode::kIdle;
    trajectory_.clear();
  }

  DeltaRobot robot_;
  delta_motion::CartesianTrajectoryGenerator planner_;
  delta_motion::MotionLimits motion_limits_{
      kDefaultVelocityMmS * mmtm,
      kDefaultAccelerationMmS2 * mmtm,
  };
  Point current_tcp_m_{delta_robot_config::kHomeTcpPositionM};
  sensor_msgs::msg::JointState joint_state_;

  rclcpp::TimerBase::SharedPtr motion_timer_;
  rclcpp::TimerBase::SharedPtr idle_state_timer_;

  MotionMode mode_{MotionMode::kIdle};
  std::string active_motion_description_;
  delta_motion::TrajectoryPlayer trajectory_;
  delta_motion::JogSession jog_;

  rclcpp::Subscription<my_delta_robot::msg::LinearSpeedXYZ>::SharedPtr
      segment_subscription_;
  rclcpp::Subscription<my_delta_robot::msg::CartesianJog>::SharedPtr
      jog_subscription_;
  rclcpp::Subscription<my_delta_robot::msg::CircleXYZ>::SharedPtr
      circle_subscription_;
  rclcpp::Subscription<my_delta_robot::msg::VmaxAmax>::SharedPtr
      motion_limits_subscription_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr
      joint_states_publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_publisher_;
  rclcpp::Publisher<my_delta_robot::msg::VmaxAmax>::SharedPtr
      profile_publisher_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MainNode>());
  rclcpp::shutdown();
  return 0;
}
