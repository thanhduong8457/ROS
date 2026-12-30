#pragma once

#include "common.h"

#include <string>

// Text protocol of /status_delta. The prefixes and command descriptions are
// parsed by draw_node and by python_scripts/status_protocol.py.
//
//   DONE <command>                 the active motion finished
//   FAILED: <reason>               a command was invalid or its motion aborted
//   REJECTED: <command> - <reason> another motion is active; it is unaffected
namespace delta_status {

enum class Kind { kUnknown, kDone, kFailed, kRejected };

inline Kind parseKind(const std::string &status) {
  const auto starts_with = [&status](const char *prefix) {
    return status.rfind(prefix, 0) == 0;
  };
  if (starts_with("DONE")) {
    return Kind::kDone;
  }
  if (starts_with("FAILED:")) {
    return Kind::kFailed;
  }
  if (starts_with("REJECTED:")) {
    return Kind::kRejected;
  }
  return Kind::kUnknown;
}

inline std::string formatPoint(const Point &point_mm) {
  return "(" + std::to_string(point_mm.x) + ", " + std::to_string(point_mm.y) +
         ", " + std::to_string(point_mm.z) + ")";
}

// Identifies a line by its target, because main_node chooses the start.
inline std::string lineTarget(const Point &target_mm) {
  return "-> " + formatPoint(target_mm);
}

inline std::string describeLine(const Point &start_mm, const Point &target_mm) {
  return "line " + formatPoint(start_mm) + " " + lineTarget(target_mm);
}

inline std::string describeCircle(const Point &center_mm, double radius_mm) {
  return "circle center=" + formatPoint(center_mm) +
         ", radius=" + std::to_string(radius_mm);
}

inline std::string done(const std::string &command) {
  return "DONE " + command;
}

inline std::string failed(const std::string &reason) {
  return "FAILED: " + reason;
}

inline std::string rejected(const std::string &command) {
  return "REJECTED: " + command + " - another motion is active";
}

inline bool mentions(const std::string &status, const std::string &command) {
  return status.find(command) != std::string::npos;
}

} // namespace delta_status
