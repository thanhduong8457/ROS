/**
 * Unit test for delta_robot kinematics (inverse and trajectory).
 */
#include "cartesian_jog.hpp"
#include "command_validation.hpp"
#include "delta_robot.h"
#include "drawing_sequence.hpp"
#include "joint_state_config.hpp"
#include "motion_execution.hpp"
#include "motion_planner.hpp"
#include "motion_status.hpp"
#include "shape_path.hpp"
#include <array>
#include <chrono>
#include <cmath>
#include <gtest/gtest.h>
#include <limits>
#include <string>
#include <vector>

TEST(DeltaRobot, CheckedInverseAtHomeIsFiniteAndSymmetric) {
  const DeltaRobot robot;
  const auto result =
      robot.inverseChecked(delta_robot_config::kHomeTcpPositionM);

  ASSERT_TRUE(result.ok) << result.error;
  EXPECT_TRUE(std::isfinite(result.theta.angle1));
  EXPECT_TRUE(std::isfinite(result.theta.angle2));
  EXPECT_TRUE(std::isfinite(result.theta.angle3));
  EXPECT_NEAR(result.theta.angle1, result.theta.angle2, 1e-6);
  EXPECT_NEAR(result.theta.angle2, result.theta.angle3, 1e-6);
}

TEST(DeltaRobot, CheckedInverseRejectsInvalidPoint) {
  const DeltaRobot robot;
  EXPECT_FALSE(robot.inverseChecked(Point(0.0, 0.0, 0.0)).ok);

  const double infinity = std::numeric_limits<double>::infinity();
  const auto non_finite = robot.inverseChecked(Point(infinity, 0.0, -0.4));
  EXPECT_FALSE(non_finite.ok);
  EXPECT_EQ(non_finite.error, "IK point coordinates must be finite");
}

TEST(DeltaRobot, AllHomeJointPositionsMatchRegressionAndAreFinite) {
  const DeltaRobot robot;
  const Point tcp = delta_robot_config::kHomeTcpPositionM;
  const auto ik = robot.inverseChecked(tcp);
  ASSERT_TRUE(ik.ok) << ik.error;

  DeltaRobot::JointPositions joints{};
  ASSERT_TRUE(robot.createJointStatePositions(tcp, ik.theta, joints));

  const DeltaRobot::JointPositions expected{
      0.000266315,  0.000266533, 0.000266315,  0.9382, 7.38599e-08, 0.9382,
      -1.32324e-11, 0.9382,      -7.38454e-08, 0.0,    0.0,         -0.375,
  };
  for (std::size_t i = 0; i < joints.size(); ++i) {
    EXPECT_TRUE(std::isfinite(joints[i])) << "joint index " << i;
    EXPECT_NEAR(joints[i], expected[i], 1e-4) << "joint index " << i;
  }
}

TEST(DeltaRobot, OffAxisJointMappingIsFiniteAndMapsTcpExactly) {
  const DeltaRobot robot;
  const Point tcp(0.04, -0.025, -0.42);
  const auto ik = robot.inverseChecked(tcp);
  ASSERT_TRUE(ik.ok) << ik.error;

  DeltaRobot::JointPositions joints{};
  ASSERT_TRUE(robot.createJointStatePositions(tcp, ik.theta, joints));
  EXPECT_TRUE(delta_robot_validation::areFinite(joints));
  EXPECT_NE(joints[0], joints[1]);
  EXPECT_NE(joints[1], joints[2]);
  EXPECT_DOUBLE_EQ(joints[9], tcp.x);
  EXPECT_DOUBLE_EQ(joints[10], tcp.y);
  EXPECT_DOUBLE_EQ(joints[11], tcp.z);

  const DeltaRobot::JointPositions expected{
      0.36949160556109412,
      0.14383884308778808,
      0.15305894721082278,
      1.2143858069854947,
      -0.0035497603461579,
      1.1498504181870488,
      -0.08612794908206822,
      1.1522457547132301,
      0.08969146461821546,
      0.04,
      -0.025,
      -0.42,
  };
  for (std::size_t i = 0; i < joints.size(); ++i) {
    EXPECT_NEAR(joints[i], expected[i], 1e-10) << "joint index " << i;
  }
}

TEST(DeltaRobot, JointMappingRejectsNonFiniteInput) {
  const DeltaRobot robot;
  DeltaRobot::JointPositions joints{};
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(
      robot.createJointStatePositions(Point(nan, 0.0, -0.4), Theta{}, joints));
  EXPECT_FALSE(robot.createJointStatePositions(Point(0.0, 0.0, -0.4),
                                               Theta{nan, 0.0, 0.0}, joints));
}

TEST(CartesianJog, AcceleratesAlongRequestedAxis) {
  const Point start(0.01, 0.02, -0.4);
  const auto step =
      delta_motion::advanceJog(start, Point(0.0, 1.0, 0.0), 0.0, 0.1, 0.5, 0.1);

  EXPECT_DOUBLE_EQ(step.position_m.x, start.x);
  EXPECT_NEAR(step.position_m.y, 0.0225, 1e-12);
  EXPECT_DOUBLE_EQ(step.position_m.z, start.z);
  EXPECT_NEAR(step.speed_mps, 0.05, 1e-12);
  EXPECT_NEAR(step.acceleration_mps2, 0.5, 1e-12);
}

TEST(CartesianJog, CapsSpeedAndMovesInNegativeDirection) {
  const Point start(0.01, 0.02, -0.4);
  const auto step = delta_motion::advanceJog(start, Point(-1.0, 0.0, 0.0), 0.09,
                                             0.1, 0.5, 0.1);

  EXPECT_NEAR(step.position_m.x, 0.0005, 1e-12);
  EXPECT_DOUBLE_EQ(step.position_m.y, start.y);
  EXPECT_NEAR(step.speed_mps, 0.1, 1e-12);
  EXPECT_NEAR(step.acceleration_mps2, 0.1, 1e-12);
}

TEST(JogSession, RampsUpAndTimesOutWithoutRefresh) {
  using namespace std::chrono_literals;
  const delta_motion::SteadyClock::time_point start{};
  const Point tcp(0.0, 0.0, -0.4);
  delta_motion::JogSession jog;
  jog.start(4, Point(1.0, 0.0, 0.0), 0.05, start);

  EXPECT_FALSE(jog.advance(tcp, 1.0, start).has_value());
  const auto step = jog.advance(tcp, 1.0, start + 10ms);
  ASSERT_TRUE(step.has_value());
  EXPECT_NEAR(step->path_velocity_mps, 0.01, 1e-12);
  EXPECT_NEAR(step->position_m.x, 0.00005, 1e-12);

  // A late tick is capped, so a stall cannot make the TCP jump.
  const auto late = jog.advance(tcp, 1.0, start + 250ms);
  ASSERT_TRUE(late.has_value());
  EXPECT_NEAR(late->path_velocity_mps, 0.03, 1e-12);

  EXPECT_FALSE(jog.timedOut(start + 300ms));
  EXPECT_TRUE(jog.timedOut(start + 301ms));
  jog.refresh(0.05, start + 290ms);
  EXPECT_FALSE(jog.timedOut(start + 590ms));
}

TEST(TrajectoryPlayer, SelectsSamplesByElapsedTimeAndEndsOnLast) {
  using namespace std::chrono_literals;
  const delta_motion::SteadyClock::time_point start{};
  std::vector<delta_motion::TrajectorySample> samples(4);
  for (std::size_t i = 0; i < samples.size(); ++i) {
    samples[i].time_s = 0.001 * static_cast<double>(i);
  }
  delta_motion::TrajectoryPlayer player;
  EXPECT_EQ(player.nextDue(start), nullptr);
  player.start(samples, start);

  EXPECT_EQ(player.nextDue(start), nullptr);
  const auto *skipped_ahead = player.nextDue(start + 2500us);
  ASSERT_NE(skipped_ahead, nullptr);
  EXPECT_DOUBLE_EQ(skipped_ahead->time_s, 0.002);
  EXPECT_FALSE(player.finished());
  EXPECT_EQ(player.nextDue(start + 2600us), nullptr);

  const auto *last = player.nextDue(start + 1s);
  ASSERT_NE(last, nullptr);
  EXPECT_DOUBLE_EQ(last->time_s, 0.003);
  EXPECT_TRUE(player.finished());
}

TEST(MotionStatus, FormatsParsesAndMatchesCommands) {
  using delta_status::Kind;
  const Point start(0.0, 0.0, -375.0);
  const Point target(1.0, 2.0, -400.0);
  const std::string line = delta_status::describeLine(start, target);
  EXPECT_EQ(line, "line (0.000000, 0.000000, -375.000000) -> "
                  "(1.000000, 2.000000, -400.000000)");

  EXPECT_EQ(delta_status::parseKind(delta_status::done(line)), Kind::kDone);
  EXPECT_EQ(delta_status::parseKind(delta_status::failed("x")), Kind::kFailed);
  EXPECT_EQ(delta_status::parseKind(delta_status::rejected(line)),
            Kind::kRejected);
  EXPECT_EQ(delta_status::parseKind("other"), Kind::kUnknown);

  EXPECT_TRUE(delta_status::mentions(delta_status::done(line),
                                     delta_status::lineTarget(target)));
  EXPECT_FALSE(delta_status::mentions(delta_status::done(line),
                                      delta_status::lineTarget(start)));
}

TEST(CartesianTrajectory, SamplesStraightLineWithTrapezoidState) {
  delta_motion::CartesianTrajectoryGenerator generator;
  delta_motion::MotionLimits limits;
  limits.max_velocity_mps = 0.5;
  limits.max_acceleration_mps2 = 5.0;

  Point start(0.0, 0.0, -0.375);
  Point target(0.05, 0.025, -0.425);
  auto plan = generator.planLine(start, target, limits, 0.001);

  ASSERT_TRUE(plan.ok) << plan.error;
  ASSERT_GT(plan.samples.size(), 2u);
  EXPECT_NEAR(plan.samples.front().position_m.x, start.x, 1e-9);
  EXPECT_NEAR(plan.samples.front().position_m.y, start.y, 1e-9);
  EXPECT_NEAR(plan.samples.front().position_m.z, start.z, 1e-9);
  EXPECT_NEAR(plan.samples.back().position_m.x, target.x, 1e-9);
  EXPECT_NEAR(plan.samples.back().position_m.y, target.y, 1e-9);
  EXPECT_NEAR(plan.samples.back().position_m.z, target.z, 1e-9);
  EXPECT_NEAR(plan.samples.back().path_velocity_mps, 0.0, 1e-9);

  const double dx = target.x - start.x;
  const double dy = target.y - start.y;
  const double dz = target.z - start.z;
  const double distance = std::sqrt(dx * dx + dy * dy + dz * dz);

  for (const auto &sample : plan.samples) {
    const double s = sample.path_position_m / distance;
    EXPECT_NEAR(sample.position_m.x, start.x + dx * s, 1e-8);
    EXPECT_NEAR(sample.position_m.y, start.y + dy * s, 1e-8);
    EXPECT_NEAR(sample.position_m.z, start.z + dz * s, 1e-8);
    EXPECT_LE(std::abs(sample.path_velocity_mps),
              limits.max_velocity_mps + 1e-9);
  }
}

TEST(CartesianTrajectory, UsesTriangularProfileForShortMove) {
  delta_motion::CartesianTrajectoryGenerator generator;
  delta_motion::MotionLimits limits{2.0, 1.0};

  const auto plan = generator.planLine(Point(0.0, 0.0, -0.375),
                                       Point(0.01, 0.0, -0.375), limits, 0.001);

  ASSERT_TRUE(plan.ok) << plan.error;
  EXPECT_TRUE(plan.triangular);
  EXPECT_GT(plan.duration_s, 0.0);
  EXPECT_NEAR(plan.samples.back().position_m.x, 0.01, 1e-12);
  EXPECT_DOUBLE_EQ(plan.samples.back().path_velocity_mps, 0.0);
}

TEST(CartesianTrajectory, RejectsNonFiniteInputAndExcessiveSampleCount) {
  delta_motion::CartesianTrajectoryGenerator generator;
  delta_motion::MotionLimits limits{1.0, 1.0};
  const double nan = std::numeric_limits<double>::quiet_NaN();

  const auto non_finite = generator.planLine(
      Point(nan, 0.0, 0.0), Point(1.0, 0.0, 0.0), limits, 0.001);
  EXPECT_FALSE(non_finite.ok);
  EXPECT_EQ(non_finite.error, "Start and target coordinates must be finite");

  const auto excessive = generator.planLine(Point(0.0, 0.0, 0.0),
                                            Point(1.0, 0.0, 0.0), limits, 1e-9);
  EXPECT_FALSE(excessive.ok);
  EXPECT_EQ(excessive.error, "Trajectory requires too many samples");
}

TEST(CartesianTrajectory, RejectsInvalidCommonPlanningArguments) {
  const delta_motion::CartesianTrajectoryGenerator generator;
  const delta_motion::MotionLimits valid_limits{1.0, 1.0};
  const Point start(0.0, 0.0, -0.4);
  const Point target(0.1, 0.0, -0.4);

  EXPECT_EQ(generator.planLine(start, start, valid_limits, 0.001).error,
            "Start and target are identical");
  EXPECT_EQ(generator.planLine(start, target, valid_limits, 0.0).error,
            "Sample period must be positive");
  EXPECT_EQ(
      generator
          .planLine(start, target, delta_motion::MotionLimits{0.0, 1.0}, 0.001)
          .error,
      "Velocity and acceleration limits must be positive");
  EXPECT_EQ(generator.planCircle(start, 0.025, false, valid_limits, -0.1).error,
            "Sample period must be positive");
}

TEST(CartesianTrajectory, SamplesContinuousCircleWithTangentVelocity) {
  delta_motion::CartesianTrajectoryGenerator generator;
  const delta_motion::MotionLimits limits{0.25, 1.0};
  const Point center(-0.1, -0.1, -0.473);
  constexpr double radius = 0.025;

  const auto plan = generator.planCircle(center, radius, false, limits, 0.001);

  ASSERT_TRUE(plan.ok) << plan.error;
  ASSERT_GT(plan.samples.size(), 100u);
  EXPECT_NEAR(plan.samples.front().position_m.x, center.x + radius, 1e-12);
  EXPECT_NEAR(plan.samples.front().position_m.y, center.y, 1e-12);
  EXPECT_NEAR(plan.samples.back().position_m.x,
              plan.samples.front().position_m.x, 1e-12);
  EXPECT_NEAR(plan.samples.back().position_m.y,
              plan.samples.front().position_m.y, 1e-12);

  for (const auto &sample : plan.samples) {
    const double dx = sample.position_m.x - center.x;
    const double dy = sample.position_m.y - center.y;
    EXPECT_NEAR(std::hypot(dx, dy), radius, 1e-10);
    EXPECT_NEAR(sample.position_m.z, center.z, 1e-12);
    EXPECT_NEAR(dx * sample.velocity_mps.x + dy * sample.velocity_mps.y, 0.0,
                1e-10);
    EXPECT_LE(
        std::hypot(sample.acceleration_mps2.x, sample.acceleration_mps2.y),
        limits.max_acceleration_mps2 + 1e-9);
  }

  const auto &moving_sample = plan.samples[plan.samples.size() / 2];
  EXPECT_GT(
      std::hypot(moving_sample.velocity_mps.x, moving_sample.velocity_mps.y),
      0.0);
}

TEST(CartesianTrajectory, SupportsClockwiseCircleAndRejectsInvalidRadius) {
  delta_motion::CartesianTrajectoryGenerator generator;
  const delta_motion::MotionLimits limits{0.25, 1.0};
  const Point center(0.0, 0.0, -0.473);

  const auto clockwise =
      generator.planCircle(center, 0.025, true, limits, 0.001);
  ASSERT_TRUE(clockwise.ok) << clockwise.error;
  ASSERT_GT(clockwise.samples.size(), 2u);
  EXPECT_LT(clockwise.samples[1].velocity_mps.y, 0.0);

  const auto invalid = generator.planCircle(center, 0.0, false, limits, 0.001);
  EXPECT_FALSE(invalid.ok);
  EXPECT_EQ(invalid.error, "Circle radius must be positive");
}

TEST(CommandValidation, RejectsInvalidLimitsAndCoordinates) {
  const double infinity = std::numeric_limits<double>::infinity();
  const double nan = std::numeric_limits<double>::quiet_NaN();

  EXPECT_TRUE(
      delta_robot_validation::validateMotionLimits(5000.5, 100.25).empty());
  EXPECT_FALSE(
      delta_robot_validation::validateMotionLimits(0.0, 100.0).empty());
  EXPECT_FALSE(
      delta_robot_validation::validateMotionLimits(5000.0, -1.0).empty());
  EXPECT_FALSE(
      delta_robot_validation::validateMotionLimits(infinity, 100.0).empty());
  EXPECT_TRUE(delta_robot_validation::isFinitePoint(Point(0.0, 0.0, -0.375)));
  EXPECT_FALSE(
      delta_robot_validation::isFinitePoint(Point(0.0, infinity, 0.0)));
  EXPECT_TRUE(delta_robot_validation::pointsNear(
      Point(0.0, 0.0, 0.0), Point(0.0001, 0.0, 0.0), 0.001));
  EXPECT_FALSE(delta_robot_validation::pointsNear(
      Point(0.0, 0.0, 0.0), Point(0.0001, 0.0, 0.0), -1.0));
  EXPECT_FALSE(
      delta_robot_validation::areFinite(std::array<double, 2>{0.0, nan}));
}

TEST(ShapePath, RectangleAndTriangleCloseBeforeReturningHome) {
  const std::array<Point, 4> corners = {
      Point{0.0, 10.0, -453.0},
      Point{-10.0, 0.0, -453.0},
      Point{0.0, -10.0, -453.0},
      Point{10.0, 0.0, -453.0},
  };
  const Point home(0.0, 0.0, -375.0);

  const auto rectangle = delta_drawing::rectanglePath(corners, 20.0, home);
  ASSERT_EQ(rectangle.size(), 6u);
  EXPECT_EQ(rectangle.front(), rectangle[4]);
  EXPECT_EQ(rectangle.back(), home);

  const auto triangle = delta_drawing::trianglePath(corners, 20.0, home);
  ASSERT_EQ(triangle.size(), 5u);
  EXPECT_EQ(triangle.front(), triangle[3]);
  EXPECT_EQ(triangle.back(), home);
}

TEST(DrawingSequence, SkipsReachedLinesButNeverTheCircle) {
  using Kind = delta_drawing::DrawStep::Kind;
  const Point center(-100.0, -100.0, -473.0);
  const Point circle_start(-75.0, -100.0, -473.0);

  delta_drawing::DrawingSequence sequence;
  sequence.setCurrentPoint(circle_start);
  sequence.begin("circle",
                 delta_drawing::circleSteps(center, 25.0, circle_start));
  ASSERT_NE(sequence.next(), nullptr);
  EXPECT_EQ(sequence.next()->kind, Kind::kCircle);

  sequence.completeStep();
  EXPECT_EQ(sequence.next(), nullptr);
  EXPECT_TRUE(sequence.active());
  sequence.clear();
  EXPECT_FALSE(sequence.active());
}

TEST(DrawingSequence, ApproachesDrawsAndReturns) {
  using Kind = delta_drawing::DrawStep::Kind;
  const Point home(0.0, 0.0, -375.0);
  delta_drawing::DrawingSequence sequence;
  sequence.setCurrentPoint(home);
  sequence.begin("circle", delta_drawing::circleSteps(
                               Point(-100.0, -100.0, -473.0), 25.0, home));

  std::vector<Kind> kinds;
  while (const auto *step = sequence.next()) {
    kinds.push_back(step->kind);
    sequence.completeStep();
  }
  EXPECT_EQ(kinds,
            (std::vector<Kind>{Kind::kLine, Kind::kCircle, Kind::kLine}));
  EXPECT_EQ(sequence.currentPoint(), home);
}

TEST(DrawingSequence, TreatsFloat32RoundingAsSameTarget) {
  delta_drawing::DrawingSequence sequence;
  sequence.setCurrentPoint(Point(static_cast<float>(-74.9), 0.0, -400.0));
  sequence.begin("line",
                 {delta_drawing::DrawStep::line(Point(-74.9, 0.0, -400.0))});
  EXPECT_EQ(sequence.next(), nullptr);
}

TEST(ShapePath, RejectsNonFinitePointsAndOffsets) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  std::array<Point, 4> corners = {
      Point{0.0, 10.0, -453.0},
      Point{-10.0, 0.0, -453.0},
      Point{0.0, -10.0, -453.0},
      Point{10.0, 0.0, -453.0},
  };
  const Point home(0.0, 0.0, -375.0);

  corners[1].x = nan;
  EXPECT_TRUE(delta_drawing::rectanglePath(corners, 20.0, home).empty());
  EXPECT_TRUE(delta_drawing::trianglePath(corners, 20.0, home).empty());
  corners[1].x = -10.0;
  EXPECT_TRUE(delta_drawing::rectanglePath(corners, nan, home).empty());
  EXPECT_TRUE(delta_drawing::trianglePath(corners, -1.0, home).empty());
}
