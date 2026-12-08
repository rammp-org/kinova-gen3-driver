#include "kinova_lowlevel/interface/joint_limits.h"

#include <gtest/gtest.h>

#include <limits>

#include "kinova_lowlevel/dynamics.h"
using namespace kinova;
using namespace kinova::interface;

namespace {
// Test URDF (2f85): joint index 1 is +-2.41, index 3 +-2.66, index 5 +-2.23; the
// others are continuous.
struct Limits {
  JointVec lo, hi;
  Limits() {
    Dynamics dyn(URDF_PATH);
    dyn.joint_limits(lo, hi);
  }
};
}  // namespace

TEST(JointLimits, OvershootSignedAndContinuousZero) {
  Limits l;
  JointVec q = JointVec::Zero();
  q[3] = l.lo[3] - 0.10;
  q[1] = l.hi[1] + 0.09;
  q[0] = 10.0;  // continuous
  const JointVec o = limit_overshoot(q, l.lo, l.hi);
  EXPECT_NEAR(o[3], -0.10, 1e-12);
  EXPECT_NEAR(o[1], 0.09, 1e-12);
  EXPECT_EQ(o[0], 0.0);
  EXPECT_EQ(o[5], 0.0);
}

TEST(JointLimits, ToleranceDoesNotFlap) {
  Limits l;
  JointVec q = JointVec::Zero();
  q[3] = l.lo[3] - 0.009;
  EXPECT_FALSE(any_out(limit_overshoot(q, l.lo, l.hi)));
  q[3] = l.lo[3] - 0.011;
  EXPECT_TRUE(any_out(limit_overshoot(q, l.lo, l.hi)));
}

TEST(JointLimits, MessageExact) {
  Limits l;
  JointVec q = JointVec::Zero();
  q[3] = l.lo[3] - 0.104;
  EXPECT_EQ(out_of_limits_message(limit_overshoot(q, l.lo, l.hi)),
            "joint 4 is 0.104 rad past its lower limit; call /recover_joint_limits");
  q[1] = l.hi[1] + 0.05;
  EXPECT_EQ(out_of_limits_message(limit_overshoot(q, l.lo, l.hi)),
            "joint 2 is 0.050 rad past its upper limit, joint 4 is 0.104 rad past its lower "
            "limit; call /recover_joint_limits");
  EXPECT_EQ(out_of_limits_message(JointVec::Zero()), "");
}

TEST(JointLimits, RecoveringMessageExact) {
  JointVec to_go = JointVec::Zero();
  to_go[3] = 0.06;
  std::array<bool, kNumJoints> moving{};
  moving[3] = true;
  EXPECT_EQ(recovering_message(to_go, moving), "recovering: joint 4, 0.06 rad to go");
  moving[1] = true;
  to_go[1] = 0.031;
  EXPECT_EQ(recovering_message(to_go, moving),
            "recovering: joint 2, 0.03 rad to go; joint 4, 0.06 rad to go");
}

TEST(JointLimits, RecoveryTargetOnlyOffenders) {
  Limits l;
  JointVec q = JointVec::Constant(0.3);
  q[3] = l.lo[3] - 0.10;
  q[5] = l.lo[5] - 0.005;  // inside the tolerance: not an offender
  const JointVec t = recovery_target(q, l.lo, l.hi);
  EXPECT_NEAR(t[3], l.lo[3] + kRecoveryMargin, 1e-12);
  for (int i = 0; i < kNumJoints; ++i)
    if (i != 3) EXPECT_EQ(t[i], q[i]) << "joint index " << i;
}

TEST(JointLimits, RecoveryTrajectorySpeedBound) {
  Limits l;
  JointVec q = JointVec::Constant(0.3);
  q[3] = l.lo[3] - 0.24;
  q[1] = l.hi[1] + 0.05;
  const Trajectory tr = recovery_trajectory(q, l.lo, l.hi);
  ASSERT_EQ(tr.points.size(), 2u);
  EXPECT_EQ(tr.points.front().q, q);
  EXPECT_EQ(tr.points.back().q, recovery_target(q, l.lo, l.hi));
  const double T = tr.duration_s(), dt = 0.001;
  JointVec prev = sample(tr, 0.0);
  for (double t = dt; t <= T + dt; t += dt) {
    const JointVec cur = sample(tr, t);
    for (int i = 0; i < kNumJoints; ++i) {
      ASSERT_LE(std::abs(cur[i] - prev[i]) / dt, kRecoverySpeed * 1.001) << "joint index " << i;
      if (i != 1 && i != 3) ASSERT_NEAR(cur[i], q[i], 1e-12) << "joint index " << i << " moved";
    }
    prev = cur;
  }
}

TEST(JointLimits, RecoveryTrajectoryEmptyWhenWithin) {
  Limits l;
  EXPECT_TRUE(recovery_trajectory(JointVec::Zero(), l.lo, l.hi).points.empty());
}

// --- plan_recovery: one measurement or nothing (#125 review). ---

TEST(JointLimits, PlanRecoveryIsTheRecoveryTrajectoryOfAGoodRead) {
  Limits l;
  JointVec q = JointVec::Constant(0.3);
  q[3] = l.lo[3] - 0.24;
  const Trajectory want = recovery_trajectory(q, l.lo, l.hi);
  const Trajectory got = plan_recovery(true, q, l.lo, l.hi, false);
  ASSERT_EQ(got.points.size(), 2u);
  EXPECT_EQ(got.points.front().q, q);
  EXPECT_EQ(got.points.back().q, want.points.back().q);
  EXPECT_DOUBLE_EQ(got.duration_s(), want.duration_s());
  EXPECT_TRUE(plan_recovery(true, JointVec::Zero(), l.lo, l.hi, false).points.empty());
}

// A failed snapshot read leaves q holding an older posture (the last goal's ticks, or
// zeros). Every joint the recovery does not move is commanded to stay at q, so
// building from it would move joints that are not out.
TEST(JointLimits, PlanRecoveryBuildsNothingFromAFailedRead) {
  Limits l;
  JointVec stale = JointVec::Constant(0.3);
  stale[3] = l.lo[3] - 0.10;
  EXPECT_TRUE(plan_recovery(false, stale, l.lo, l.hi, false).points.empty());
  EXPECT_TRUE(plan_recovery(false, stale, l.lo, l.hi, true).points.empty());
}

TEST(JointLimits, PlanRecoveryBuildsNothingFromANonFiniteQ) {
  Limits l;
  JointVec q = JointVec::Constant(0.3);
  q[3] = l.lo[3] - 0.10;
  q[0] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_TRUE(plan_recovery(true, q, l.lo, l.hi, false).points.empty());
  q[0] = std::numeric_limits<double>::infinity();
  EXPECT_TRUE(plan_recovery(true, q, l.lo, l.hi, false).points.empty());
}

// The startup jog is capped on the q it is built from; a recovery someone asked for
// is not capped at all.
TEST(JointLimits, PlanRecoveryCapsOnlyTheStartupJog) {
  Limits l;
  JointVec q = JointVec::Constant(0.3);
  q[3] = l.lo[3] - (kStartupJogMax - 0.01);
  EXPECT_EQ(plan_recovery(true, q, l.lo, l.hi, true).points.size(), 2u);
  q[3] = l.lo[3] - (kStartupJogMax + 0.01);
  EXPECT_TRUE(plan_recovery(true, q, l.lo, l.hi, true).points.empty());
  EXPECT_EQ(plan_recovery(true, q, l.lo, l.hi, false).points.size(), 2u);
  // Any one joint over the cap rules the whole jog out.
  q[3] = l.lo[3] - 0.05;
  q[1] = l.hi[1] + (kStartupJogMax + 0.01);
  EXPECT_TRUE(plan_recovery(true, q, l.lo, l.hi, true).points.empty());
}

TEST(JointLimits, RecoveryArrived) {
  Limits l;
  JointVec q0 = JointVec::Constant(0.3);
  q0[3] = l.lo[3] - 0.10;
  const JointVec target = recovery_target(q0, l.lo, l.hi);
  EXPECT_TRUE(recovery_arrived(true, target, target, l.lo, l.hi));
  JointVec q = target;
  q[3] -= kRecoveryArrivalTolerance / 2.0;
  EXPECT_TRUE(recovery_arrived(true, q, target, l.lo, l.hi)) << "a cycle of servo lag";
  EXPECT_FALSE(recovery_arrived(true, q0, target, l.lo, l.hi)) << "never moved";
  q = target;
  q[3] = l.lo[3] + 0.02;  // back inside, 0.03 short
  EXPECT_FALSE(recovery_arrived(true, q, target, l.lo, l.hi));
  q = target;
  q[5] += 0.05;  // a joint the recovery does not move was pushed off its target
  EXPECT_FALSE(recovery_arrived(true, q, target, l.lo, l.hi));
  q = target;
  q[0] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(recovery_arrived(true, q, target, l.lo, l.hi));
  // A failed read at the end: q is then the last good one, and proves nothing.
  EXPECT_FALSE(recovery_arrived(false, target, target, l.lo, l.hi));
}

// A continuous joint's measurement wraps at +-pi; that is not a joint off its target.
TEST(JointLimits, RecoveryArrivedAcrossTheWrap) {
  Limits l;
  JointVec target = JointVec::Constant(0.3);
  target[0] = 3.14159;
  JointVec q = target;
  q[0] = -3.14159;
  EXPECT_TRUE(recovery_arrived(true, q, target, l.lo, l.hi));
}

// --- limits_refusal_message: no answer without a measurement (#125 review). ---

TEST(JointLimits, RefusalNeedsACheckedRunAndAGoodRead) {
  Limits l;
  const JointVec in = JointVec::Constant(0.3);
  JointVec out = in;
  out[3] = l.lo[3] - 0.20;
  JointLimitsStatus s;  // the default: unchecked, kWithin
  EXPECT_EQ(limits_refusal_message(s, true, in, l.lo, l.hi), kNoFeedbackRefusal)
      << "kWithin before the first check of a run is not a measurement";
  s.checked = true;
  EXPECT_EQ(limits_refusal_message(s, true, in, l.lo, l.hi), "");
  EXPECT_EQ(limits_refusal_message(s, false, in, l.lo, l.hi), kNoFeedbackRefusal)
      << "a failed read admits nothing";
  JointVec nan = in;
  nan[2] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(limits_refusal_message(s, true, nan, l.lo, l.hi), kNoFeedbackRefusal);
  // The state lags a return to idle: the read is checked too.
  EXPECT_EQ(limits_refusal_message(s, true, out, l.lo, l.hi),
            "joint 4 is 0.200 rad past its lower limit; call /recover_joint_limits");
  // Out of limits or recovering: the state's own message, whatever the read says.
  s.state = JointLimitsState::kOutOfLimits;
  s.message = "m";
  EXPECT_EQ(limits_refusal_message(s, true, in, l.lo, l.hi), "m");
  EXPECT_EQ(limits_refusal_message(s, false, in, l.lo, l.hi), "m");
  s.checked = false;
  EXPECT_EQ(limits_refusal_message(s, true, in, l.lo, l.hi), kNoFeedbackRefusal);
}
