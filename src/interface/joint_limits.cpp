#include "kinova_lowlevel/interface/joint_limits.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
namespace kinova::interface {

const char* to_string(JointLimitsState s) {
  switch (s) {
    case JointLimitsState::kWithin:
      return "within";
    case JointLimitsState::kOutOfLimits:
      return "out_of_limits";
    case JointLimitsState::kRecovering:
      return "recovering";
  }
  return "unknown";
}

JointVec limit_overshoot(const JointVec& q, const JointVec& lo, const JointVec& hi) {
  JointVec o = JointVec::Zero();
  for (int i = 0; i < kNumJoints; ++i) {
    if (q[i] < lo[i])
      o[i] = q[i] - lo[i];
    else if (q[i] > hi[i])
      o[i] = q[i] - hi[i];
  }
  return o;
}

bool joint_out(const JointVec& overshoot, int i) {
  return std::abs(overshoot[i]) > kLimitTolerance;
}

bool any_out(const JointVec& overshoot) {
  for (int i = 0; i < kNumJoints; ++i)
    if (joint_out(overshoot, i)) return true;
  return false;
}

std::string out_of_limits_message(const JointVec& overshoot) {
  std::string m;
  for (int i = 0; i < kNumJoints; ++i) {
    if (!joint_out(overshoot, i)) continue;
    char buf[96];
    std::snprintf(buf, sizeof buf, "joint %d is %.3f rad past its %s limit", i + 1,
                  std::abs(overshoot[i]), overshoot[i] < 0.0 ? "lower" : "upper");
    if (!m.empty()) m += ", ";
    m += buf;
  }
  if (!m.empty()) m += "; call /recover_joint_limits";
  return m;
}

std::string recovering_message(const JointVec& to_go, const std::array<bool, kNumJoints>& moving) {
  std::string m;
  for (int i = 0; i < kNumJoints; ++i) {
    if (!moving[i]) continue;
    char buf[64];
    std::snprintf(buf, sizeof buf, "joint %d, %.2f rad to go", i + 1, to_go[i]);
    m += m.empty() ? "recovering: " : "; ";
    m += buf;
  }
  return m.empty() ? "recovering" : m;
}

JointVec recovery_target(const JointVec& q, const JointVec& lo, const JointVec& hi) {
  const JointVec o = limit_overshoot(q, lo, hi);
  JointVec t = q;
  for (int i = 0; i < kNumJoints; ++i) {
    if (!joint_out(o, i)) continue;
    t[i] = o[i] < 0.0 ? lo[i] + kRecoveryMargin : hi[i] - kRecoveryMargin;
  }
  return t;
}

Trajectory recovery_trajectory(const JointVec& q, const JointVec& lo, const JointVec& hi) {
  Trajectory tr;
  if (!any_out(limit_overshoot(q, lo, hi))) return tr;
  const JointVec target = recovery_target(q, lo, hi);
  const double d = (target - q).cwiseAbs().maxCoeff();
  tr.has_velocities = true;  // zero qd at both ends: a cubic Hermite, smooth start and stop
  tr.points.push_back({q, 0.0});
  tr.points.push_back({target, 1.5 * d / kRecoverySpeed});
  return tr;
}

}  // namespace kinova::interface
