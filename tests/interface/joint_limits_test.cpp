#include "kinova_lowlevel/interface/joint_limits.h"

#include <gtest/gtest.h>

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
