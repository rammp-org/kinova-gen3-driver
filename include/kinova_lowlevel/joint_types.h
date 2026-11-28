#pragma once
#include <Eigen/Core>
#include <array>
#include <cstdint>

#include "kinova_lowlevel/gripper_types.h"

namespace kinova {

inline constexpr int kNumJoints = 7;
using JointVec = Eigen::Matrix<double, kNumJoints, 1>;  // SI: rad, rad/s, N·m
// Joint-space square matrix (e.g. the mass matrix M(q)).
using JointMat = Eigen::Matrix<double, kNumJoints, kNumJoints>;

enum class ActuatorMode : uint8_t { kPosition, kVelocity, kTorque, kCurrent };

// The arm base's IMU, in the arm base frame (arm_base_link; the axes are checked
// on the arm and recorded in docs/reference/api.md). accel is the value KORTEX
// reports, in m/s^2, unchanged: no sign flip, no gravity removed. gyro is
// converted to rad/s at the Transport boundary. valid is false when the
// transport has no IMU or a value is not finite. Plain fixed-size fields: copied
// with the rest of JointFeedback every cycle, nothing allocated.
struct BaseImu {
  Eigen::Vector3d accel = Eigen::Vector3d::Zero();  // m/s^2
  Eigen::Vector3d gyro = Eigen::Vector3d::Zero();   // rad/s
  bool valid = false;
};

struct JointFeedback {
  JointVec q = JointVec::Zero();
  JointVec qd = JointVec::Zero();
  // Measured joint torque in the COMMAND convention: the torque the actuator
  // applies, ~ +g(q) at free hold -- same sign as JointCommand::torque. KORTEX
  // reports it reaction-signed; KortexTransport flips it at the boundary, and
  // SimTransport echoes the commanded torque. tau - g(q) is the model residual.
  JointVec tau = JointVec::Zero();
  JointVec current = JointVec::Zero();
  uint64_t frame_id = 0;
  bool fault = false;
  // False when the base reports it is not in low-level servoing: something (a
  // protective stop, the web app, another client) took the arm back. Defaults to
  // true so a transport with no notion of servoing modes reads as healthy.
  bool low_level = true;
  GripperFeedback gripper{};
  BaseImu base_imu{};
};

struct JointCommand {
  ActuatorMode mode = ActuatorMode::kTorque;
  JointVec position = JointVec::Zero();
  JointVec velocity = JointVec::Zero();
  JointVec torque = JointVec::Zero();
  GripperCommand gripper{};
};

constexpr double kDeg2Rad = 3.14159265358979323846 / 180.0;
constexpr double kRad2Deg = 180.0 / 3.14159265358979323846;

}  // namespace kinova
