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
// A recovery has arrived when every joint is within this of where it was sent.
// Otherwise it ends holding where the arm is, not at the target it fell short of.
inline constexpr double kRecoveryArrivalTolerance = 0.01;  // rad
// Why motion is refused while there is no measurement to check against the limits.
inline constexpr const char* kNoFeedbackRefusal = "waiting for arm feedback; try again";

enum class JointLimitsState { kWithin, kOutOfLimits, kRecovering };
const char* to_string(JointLimitsState s);

struct JointLimitsStatus {
  // False while the link is down, and from a run start (start(), a reconnect) until
  // the limits have been checked on feedback from that run. Goals, stream opens and
  // recoveries are refused meanwhile, and the fields below are still the previous
  // run's.
  bool checked = false;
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
// The recovery built from ONE measurement, or nothing (empty). `loaded` says whether
// q was read: on a failed read nothing is built whatever q holds, because a joint the
// recovery leaves alone is commanded to stay AT q, and q is then an old posture.
// Nothing either when q is not finite, and when `startup` (the unprompted jog) and a
// joint is more than kStartupJogMax out: the cap is for the posture the motion starts
// from, which may not be the one the startup check read.
Trajectory plan_recovery(bool loaded, const JointVec& q, const JointVec& lo, const JointVec& hi,
                         bool startup);
// A recovery sent to `target` has ended with the arm at q: no joint is out and every
// joint is within kRecoveryArrivalTolerance of its target. `loaded` as in
// plan_recovery: a q that was not read has not arrived anywhere.
bool recovery_arrived(bool loaded, const JointVec& q, const JointVec& target, const JointVec& lo,
                      const JointVec& hi);
// Why a goal or a stream open is refused, or empty. `s` is the Supervisor's status;
// `loaded` and q are the latest feedback read, checked as well because the state
// lags a return to idle by a few ms. No answer without a measurement: an unchecked
// run, a failed read and a non-finite q all refuse with kNoFeedbackRefusal.
std::string limits_refusal_message(const JointLimitsStatus& s, bool loaded, const JointVec& q,
                                   const JointVec& lo, const JointVec& hi);

}  // namespace kinova::interface
