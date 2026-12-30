#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <iterator>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/string.hpp"

#include "command_validation.hpp"
#include "common.h"
#include "drawing_sequence.hpp"
#include "motion_status.hpp"
#include "my_delta_robot/msg/circle_xyz.hpp"
#include "my_delta_robot/msg/linear_speed_xyz.hpp"
#include "my_delta_robot/msg/posicionxyz.hpp"
#include "shape_path.hpp"

namespace {

enum class DrawCommandType : std::int64_t {
  kCurrentPoint = my_delta_robot::msg::Posicionxyz::SET_CURRENT_POINT,
  kPathPointA = my_delta_robot::msg::Posicionxyz::SET_PATH_POINT_A,
  kPathPointB = my_delta_robot::msg::Posicionxyz::SET_PATH_POINT_B,
  kPathPointC = my_delta_robot::msg::Posicionxyz::SET_PATH_POINT_C,
  kDrawOffset = my_delta_robot::msg::Posicionxyz::SET_DRAW_OFFSET,
  kDrawRectangle = my_delta_robot::msg::Posicionxyz::DRAW_RECTANGLE,
  kDrawTriangle = my_delta_robot::msg::Posicionxyz::DRAW_TRIANGLE,
  kDrawCircle = my_delta_robot::msg::Posicionxyz::DRAW_CIRCLE,
};

constexpr double kWorkspaceMinZMm = -480.0;
constexpr double kWorkspaceMaxZMm = -375.0;
constexpr double kDefaultCircleRadiusMm = 25.0;

} // namespace

// Turns shape requests into line and circle commands for main_node, sending
// each one after the previous command is reported complete.
class DrawNode : public rclcpp::Node {
public:
  DrawNode()
      : Node("draw_node"),
        path_points_{Point{0.0, 10.0, -453.0}, Point{-10.0, 0.0, -453.0},
                     Point{0.0, -10.0, -453.0}, Point{10.0, 0.0, -453.0}} {
    RCLCPP_INFO(get_logger(), "draw_node started");

    draw_offset_mm_ =
        declare_parameter<double>("draw_offset_mm", draw_offset_mm_);
    circle_radius_mm_ =
        declare_parameter<double>("circle_radius_mm", circle_radius_mm_);
    circle_reference_mm_.x =
        declare_parameter<double>("circle_center_x_mm", circle_reference_mm_.x);
    circle_reference_mm_.y =
        declare_parameter<double>("circle_center_y_mm", circle_reference_mm_.y);
    circle_reference_mm_.z =
        declare_parameter<double>("circle_base_z_mm", circle_reference_mm_.z);
    if (!std::isfinite(draw_offset_mm_) || draw_offset_mm_ < 0.0) {
      throw std::invalid_argument(
          "draw_offset_mm must be finite and non-negative");
    }
    if (!std::isfinite(circle_radius_mm_) || circle_radius_mm_ <= 0.0) {
      throw std::invalid_argument(
          "circle_radius_mm must be finite and positive");
    }
    if (!delta_robot_validation::isFinitePoint(circle_reference_mm_)) {
      throw std::invalid_argument("circle center parameters must be finite");
    }

    draw_command_subscription_ =
        create_subscription<my_delta_robot::msg::Posicionxyz>(
            "set_current_point", 10,
            std::bind(&DrawNode::onDrawCommand, this, std::placeholders::_1));
    status_subscription_ = create_subscription<std_msgs::msg::String>(
        "status_delta", 10,
        std::bind(&DrawNode::onTrajectoryStatus, this, std::placeholders::_1));

    // Only the latest TCP matters, and main_node publishes at up to 1 kHz.
    joint_state_subscription_ =
        create_subscription<sensor_msgs::msg::JointState>(
            "joint_states", 1,
            std::bind(&DrawNode::onJointState, this, std::placeholders::_1));

    segment_publisher_ = create_publisher<my_delta_robot::msg::LinearSpeedXYZ>(
        "input_ls_final", 10);
    circle_publisher_ =
        create_publisher<my_delta_robot::msg::CircleXYZ>("input_circle", 10);
    drawing_status_publisher_ =
        create_publisher<std_msgs::msg::String>("drawing_status", 10);
  }

private:
  // Tracks the live TCP between drawings, so a path starts from and returns to
  // the real position after any move, jog, or aborted drawing.
  void onJointState(const sensor_msgs::msg::JointState::SharedPtr msg) {
    if (sequence_.active()) {
      return;
    }
    const auto position_mm = [&msg](const char *name) {
      const auto found = std::find(msg->name.begin(), msg->name.end(), name);
      const auto index =
          static_cast<std::size_t>(std::distance(msg->name.begin(), found));
      return index < msg->position.size()
                 ? msg->position[index] * mtmm
                 : std::numeric_limits<double>::quiet_NaN();
    };
    const Point tcp_mm(position_mm("act_x"), position_mm("act_y"),
                       position_mm("act_z"));
    if (delta_robot_validation::isFinitePoint(tcp_mm)) {
      sequence_.setCurrentPoint(tcp_mm);
    }
  }

  void sendNextStep() {
    const auto *step = sequence_.next();
    if (step == nullptr) {
      finishDrawing(true);
    } else if (step->kind == delta_drawing::DrawStep::Kind::kLine) {
      sendLine(step->point_mm);
    } else {
      sendCircle(step->point_mm, step->radius_mm);
    }
  }

  void sendLine(const Point &target) {
    const Point &start = sequence_.currentPoint();
    my_delta_robot::msg::LinearSpeedXYZ command;
    command.xo = start.x;
    command.yo = start.y;
    command.zo = start.z;
    command.xf = target.x;
    command.yf = target.y;
    command.zf = target.z;
    command.gripper = 0;
    // Built from the float32 fields, exactly as main_node reports them.
    command_in_flight_ =
        delta_status::lineTarget({command.xf, command.yf, command.zf});
    segment_publisher_->publish(command);

    RCLCPP_INFO(get_logger(),
                "Move from (%.2f, %.2f, %.2f) to (%.2f, %.2f, %.2f)", start.x,
                start.y, start.z, target.x, target.y, target.z);
  }

  void sendCircle(const Point &center, double radius) {
    my_delta_robot::msg::CircleXYZ command;
    command.center_x = center.x;
    command.center_y = center.y;
    command.center_z = center.z;
    command.radius = radius;
    command.clockwise = false;
    command_in_flight_ = delta_status::describeCircle(center, radius);
    circle_publisher_->publish(command);

    RCLCPP_INFO(get_logger(),
                "Drawing continuous circle: center=(%.2f, %.2f, %.2f), "
                "radius=%.2f mm",
                center.x, center.y, center.z, radius);
  }

  void onTrajectoryStatus(const std_msgs::msg::String::SharedPtr msg) {
    if (!sequence_.active()) {
      return;
    }
    RCLCPP_INFO(get_logger(), "status from main_node: %s", msg->data.c_str());

    const bool is_ours = delta_status::mentions(msg->data, command_in_flight_);
    switch (delta_status::parseKind(msg->data)) {
    case delta_status::Kind::kDone:
      if (is_ours) {
        sequence_.completeStep();
        sendNextStep();
      }
      return;
    case delta_status::Kind::kRejected:
      if (is_ours) {
        finishDrawing(false, msg->data);
      }
      return;
    case delta_status::Kind::kFailed:
      // Failures carry no command, but only the active motion can fail.
      finishDrawing(false, msg->data);
      return;
    case delta_status::Kind::kUnknown:
      RCLCPP_WARN(get_logger(), "Ignoring unrecognized trajectory status");
      return;
    }
  }

  void onDrawCommand(const my_delta_robot::msg::Posicionxyz::SharedPtr msg) {
    if (sequence_.active()) {
      RCLCPP_WARN(get_logger(), "Draw command rejected because a drawing "
                                "command is already active");
      return;
    }

    const Point value(msg->x0, msg->y0, msg->z0);
    if (!delta_robot_validation::isFinitePoint(value)) {
      RCLCPP_ERROR(get_logger(), "Draw command contains non-finite values");
      return;
    }

    const auto type = static_cast<DrawCommandType>(msg->type);
    switch (type) {
    case DrawCommandType::kCurrentPoint:
      setCurrentPoint(value);
      return;
    case DrawCommandType::kPathPointA:
    case DrawCommandType::kPathPointB:
    case DrawCommandType::kPathPointC:
      setPathPoint(type, value);
      return;
    case DrawCommandType::kDrawOffset:
      setOffset(draw_offset_mm_, msg->x0, "Draw Z offset");
      return;
    case DrawCommandType::kDrawRectangle:
      startDrawing(
          "rectangle",
          delta_drawing::lineSteps(delta_drawing::rectanglePath(
              path_points_, draw_offset_mm_, sequence_.currentPoint())));
      return;
    case DrawCommandType::kDrawTriangle:
      startDrawing(
          "triangle",
          delta_drawing::lineSteps(delta_drawing::trianglePath(
              path_points_, draw_offset_mm_, sequence_.currentPoint())));
      return;
    case DrawCommandType::kDrawCircle: {
      const Point center{circle_reference_mm_.x, circle_reference_mm_.y,
                         circle_reference_mm_.z - draw_offset_mm_};
      startDrawing("circle",
                   delta_drawing::circleSteps(center, circle_radius_mm_,
                                              sequence_.currentPoint()));
      return;
    }
    default:
      RCLCPP_WARN(get_logger(), "Unknown set_current_point type: %lld",
                  static_cast<long long>(msg->type));
      return;
    }
  }

  void setCurrentPoint(const Point &requested) {
    if (requested.z > kWorkspaceMaxZMm || requested.z < kWorkspaceMinZMm) {
      RCLCPP_ERROR(get_logger(),
                   "Current point rejected: Z %.2f is outside [%.2f, %.2f] mm",
                   requested.z, kWorkspaceMinZMm, kWorkspaceMaxZMm);
      return;
    }
    sequence_.setCurrentPoint(requested);
    RCLCPP_INFO(get_logger(), "Current point set to (%.2f, %.2f, %.2f)",
                requested.x, requested.y, requested.z);
  }

  void setPathPoint(DrawCommandType type, const Point &point) {
    const auto index = static_cast<std::size_t>(type);
    path_points_[index] = point;
    RCLCPP_INFO(get_logger(), "Path point %c updated to (%.2f, %.2f, %.2f)",
                static_cast<char>('A' + index), point.x, point.y, point.z);
  }

  void setOffset(double &destination, double value, const char *label) {
    if (value < 0.0) {
      RCLCPP_ERROR(get_logger(), "%s must be non-negative", label);
      return;
    }
    destination = value;
    RCLCPP_INFO(get_logger(), "%s set to %.2f mm", label, destination);
  }

  void startDrawing(const std::string &name,
                    const std::vector<delta_drawing::DrawStep> &steps) {
    sequence_.begin(name, steps);
    RCLCPP_INFO(get_logger(), "Drawing %s", name.c_str());
    publishDrawingStatus("STARTED: " + name);
    sendNextStep();
  }

  void finishDrawing(bool success, const std::string &detail = "") {
    const std::string name = sequence_.name();
    sequence_.clear();
    command_in_flight_.clear();
    if (success) {
      publishDrawingStatus("DONE: " + name);
      return;
    }
    RCLCPP_ERROR(get_logger(), "Drawing sequence stopped: %s", detail.c_str());
    publishDrawingStatus("FAILED: " + name + " - " + detail);
  }

  void publishDrawingStatus(const std::string &text) {
    std_msgs::msg::String status;
    status.data = text;
    drawing_status_publisher_->publish(status);
  }

  double draw_offset_mm_{20.0};
  double circle_radius_mm_{kDefaultCircleRadiusMm};

  std::array<Point, 4> path_points_;
  Point circle_reference_mm_{-100.0, -100.0, -453.0};

  delta_drawing::DrawingSequence sequence_;
  std::string command_in_flight_; // As main_node names it in /status_delta.

  rclcpp::Subscription<my_delta_robot::msg::Posicionxyz>::SharedPtr
      draw_command_subscription_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr status_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr
      joint_state_subscription_;
  rclcpp::Publisher<my_delta_robot::msg::LinearSpeedXYZ>::SharedPtr
      segment_publisher_;
  rclcpp::Publisher<my_delta_robot::msg::CircleXYZ>::SharedPtr
      circle_publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr drawing_status_publisher_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DrawNode>());
  rclcpp::shutdown();
  return 0;
}
