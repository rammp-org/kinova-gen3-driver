#pragma once
#include <array>
#include <cstdint>
#include <string>

#include "kinova_lowlevel/interface/trajectory_executor.h"  // Trajectory
#include "kinova_lowlevel/joint_types.h"
namespace kinova::interface {

// Joint-limit recovery (design 2026-11-28-arm-fault-recovery). The Supervisor checks
// measured q against the URDF limits at run start and at every return to idle; a
// joint past one refuses ordinary motion until recover_joint_limits() moves it back.

// How far past a limit a joint must be before it counts as out. Large enough that a
// joint parked on its limit does not flap between in and out.
inline constexpr double kLimitTolerance = 0.01;  // rad
// Where a recovery leaves a joint: this far inside the limit it was past.
inline constexpr double kRecoveryMargin = 0.05;  // rad
// Peak joint speed of a recovery (before the global speed scale, which only slows it).
inline constexpr double kRecoverySpeed = 0.1;  // rad/s
// The startup jog runs unprompted only when every overshoot is at most this.
inline constexpr double kStartupJogMax = 0.15;  // rad
// The recovery's divergence guard: a blocked joint ends it instead of the leash
// holding it against the obstruction for the whole duration.
inline constexpr double kRecoveryPathTolerance = 0.2;  // rad

enum class JointLimitsState { kWithin, kOutOfLimits, kRecovering };
const char* to_string(JointLimitsState s);

struct JointLimitsStatus {
  JointLimitsState state = JointLimitsState::kWithin;
  // Signed, as of the last check: < 0 past the lower limit, > 0 past the upper.
  JointVec overshoot = JointVec::Zero();
  // kRecovering only: |target - q| for each joint the recovery moves, from the
  // latest measured q. Zero for joints it does not move.
  JointVec to_go = JointVec::Zero();
  std::string message;  // empty when kWithin
  // Bumped once per recovery, after the state has been re-set from measured q. A
  // caller that read it before recover_joint_limits() waits for it to move.
  uint64_t recoveries_done = 0;
};

struct RecoverResult {
  bool accepted = false;
  std::string message;
};

// Signed overshoot per joint; 0 inside a limit and on continuous (infinite) joints.
JointVec limit_overshoot(const JointVec& q, const JointVec& lo, const JointVec& hi);
// Joint i (0-based) is past a limit by more than kLimitTolerance.
bool joint_out(const JointVec& overshoot, int i);
bool any_out(const JointVec& overshoot);
// "joint 4 is 0.104 rad past its lower limit; call /recover_joint_limits", joints
// 1-based, several joined with ", ". Empty when nothing is out.
std::string out_of_limits_message(const JointVec& overshoot);
// "recovering: joint 4, 0.06 rad to go", several joined with "; ".
std::string recovering_message(const JointVec& to_go, const std::array<bool, kNumJoints>& moving);
// Each joint that is out goes to its limit -/+ kRecoveryMargin; every other joint stays at q.
JointVec recovery_target(const JointVec& q, const JointVec& lo, const JointVec& hi);
// q at t = 0 to recovery_target at t = T, zero velocity at both ends (cubic Hermite,
// whose peak speed is 1.5 |d| / T), T = 1.5 max|d| / kRecoverySpeed. Empty when
// nothing is out.
Trajectory recovery_trajectory(const JointVec& q, const JointVec& lo, const JointVec& hi);

}  // namespace kinova::interface
