#include "kinova_lowlevel/joint_impedance_mode.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>

#include "kinova_lowlevel/units.h"
using namespace kinova;

namespace {
JointVec sample_q() {
  JointVec q;
  q << 0.1, 0.3, -0.2, 0.8, 0.5, -0.4, 0.2;
  return q;
}
// Isolate the impedance law: no ramp, no IK motion, no reference rate limit.
JointImpedanceParams static_params() {
  JointImpedanceParams p;
  p.gain_ramp_s = 0.0;
  p.ik.max_iters = 0;  // freeze q_d at its seeded value
  p.max_ref_speed.setConstant(1e9);
  return p;
}
}  // namespace

TEST(JointImpedance, RequiresTorqueAndPassesThroughPosition) {
  Dynamics dyn(URDF_PATH);
  JointImpedanceMode m(dyn, static_params());
  JointFeedback fb;
  fb.q = sample_q();
  fb.qd.setZero();
  for (auto x : m.required_modes()) EXPECT_EQ(x, ActuatorMode::kTorque);
  JointCommand c;
  m.on_enter(fb);
  m.compute(fb, 0.001, c);
  EXPECT_EQ(c.mode, ActuatorMode::kTorque);
  EXPECT_NEAR((c.position - fb.q).norm(), 0.0, 1e-12);
}

TEST(JointImpedance, AtReferenceZeroVelGivesGravityOnly) {
  Dynamics dyn(URDF_PATH);
  JointImpedanceMode m(dyn, static_params());
  JointFeedback fb;
  fb.q = sample_q();
  fb.qd.setZero();
  m.on_enter(fb);  // q_d := fb.q -> zero spring error
  JointCommand c;
  m.compute(fb, 0.001, c);
  JointVec g;
  dyn.gravity(fb.q, g);
  for (int i = 0; i < kNumJoints; ++i) EXPECT_NEAR(c.torque[i], g[i], 1e-9);
}

TEST(JointImpedance, ReferenceSeededAtMeasuredConfigOnEnter) {
  Dynamics dyn(URDF_PATH);
  JointImpedanceMode m(dyn, static_params());
  JointFeedback fb;
  fb.q = sample_q();
  fb.qd.setZero();
  m.on_enter(fb);
  EXPECT_NEAR((m.reference() - fb.q).norm(), 0.0, 1e-12);
}

// Keep the default IK posture/limit objectives enabled: static_params() masks
// the entry bug by disabling the solver entirely.
TEST(JointImpedance, EntryHoldsMeasuredJointsUntilAnExplicitTarget) {
  Dynamics dyn(URDF_PATH);
  JointImpedanceMode m(dyn);
  JointFeedback fb;
  fb.q = sample_q();
  fb.qd.setZero();
  m.on_enter(fb);
  JointVec gravity;
  dyn.gravity(fb.q, gravity);
  JointCommand c;
  for (int k = 0; k < 1000; ++k) {  // beyond the settle interval and gain ramp
    m.compute(fb, 0.001, c);
    ASSERT_NEAR((m.reference() - fb.q).norm(), 0.0, 1e-12);
    ASSERT_NEAR((c.torque - gravity).norm(), 0.0, 1e-9);
  }
}

TEST(JointImpedance, EntryHoldDoesNotRelatchDisplacedFeedback) {
  Dynamics dyn(URDF_PATH);
  JointImpedanceParams p;  // IK enabled, unlike static_params()
  p.gain_ramp_s = 0.0;
  JointImpedanceMode m(dyn, p);
  JointFeedback fb;
  const JointVec entry = sample_q();
  fb.q = entry;
  fb.qd.setZero();
  m.on_enter(fb);
  fb.q[0] += 0.02;
  JointVec gravity;
  dyn.gravity(fb.q, gravity);
  JointCommand c;
  for (int k = 0; k < 250; ++k) {
    m.compute(fb, 0.001, c);
    ASSERT_NEAR((m.reference() - entry).norm(), 0.0, 1e-12);
    ASSERT_NEAR(c.torque[0] - gravity[0], -p.Kq[0] * 0.02, 1e-9);
  }
}

TEST(JointImpedance, ReentryDiscardsBothKindsOfPreviousTarget) {
  Dynamics dyn(URDF_PATH);
  for (bool pose_target : {false, true}) {
    SCOPED_TRACE(pose_target);
    JointImpedanceMode m(dyn);
    JointFeedback fb;
    fb.q = sample_q();
    fb.qd.setZero();
    m.on_enter(fb);
    JointVec target = fb.q;
    target[0] += 0.1;
    if (pose_target) {
      m.set_target(dyn.fk(target));
    } else {
      m.set_target(target);
    }
    JointCommand c;
    for (int k = 0; k < 250; ++k) m.compute(fb, 0.001, c);
    ASSERT_GT((m.reference() - fb.q).norm(), 1e-6);
    m.on_exit();
    fb.q[1] += 0.05;  // re-enter at a different configuration
    m.on_enter(fb);
    for (int k = 0; k < 250; ++k) {
      m.compute(fb, 0.001, c);
      ASSERT_NEAR((m.reference() - fb.q).norm(), 0.0, 1e-12);
    }
  }
}

TEST(JointImpedance, ExplicitEntryPoseStillRunsPostureIk) {
  Dynamics dyn(URDF_PATH);
  JointImpedanceMode m(dyn);
  JointFeedback fb;
  fb.q = sample_q();
  fb.qd.setZero();
  m.on_enter(fb);
  // The very same Cartesian pose is now an explicit command: secondary IK
  // objectives must still resolve the redundant posture, as before.
  m.set_target(dyn.fk(fb.q));
  JointCommand c;
  m.compute(fb, 0.001, c);
  EXPECT_GT(m.last_ik().iters, 0);
  EXPECT_GT((m.reference() - fb.q).norm(), 1e-6);
}

TEST(JointImpedance, MatchesIndependentlyComputedLaw) {
  Dynamics dyn(URDF_PATH);
  JointImpedanceParams p = static_params();
  JointImpedanceMode m(dyn, p);
  JointFeedback enter;
  enter.q = sample_q();
  enter.qd.setZero();
  m.on_enter(enter);  // q_d := sample_q()

  JointFeedback fb;
  fb.q = sample_q();
  fb.q[1] -= 0.10;
  fb.q[4] += 0.08;  // displace from the reference
  fb.qd.setConstant(0.05);
  JointCommand c;
  m.compute(fb, 0.001, c);

  JointVec g;
  dyn.gravity(fb.q, g);
  JointMat M;
  dyn.mass_matrix(fb.q, M);
  JointVec expected;
  for (int i = 0; i < kNumJoints; ++i) {
    const double e = std::clamp(enter.q[i] - fb.q[i], -p.max_tracking_error, p.max_tracking_error);
    const double Dq = 2.0 * p.zeta * std::sqrt(p.Kq[i] * M(i, i));
    expected[i] = g[i] + p.Kq[i] * e - Dq * fb.qd[i];
    expected[i] = std::clamp(expected[i], -p.torque_limit[i], p.torque_limit[i]);
  }
  for (int i = 0; i < kNumJoints; ++i) EXPECT_NEAR(c.torque[i], expected[i], 1e-9);
}

TEST(JointImpedance, PerJointTorqueClampHonorsWristLimit) {
  Dynamics dyn(URDF_PATH);
  JointImpedanceParams p = static_params();
  p.Kq.setConstant(5000.0);
  p.max_tracking_error = 10.0;  // let the spring run away
  JointImpedanceMode m(dyn, p);
  JointFeedback enter;
  enter.q = sample_q();
  enter.qd.setZero();
  m.on_enter(enter);
  JointFeedback fb = enter;
  fb.q.array() += 0.5;  // huge error on every joint
  JointCommand c;
  m.compute(fb, 0.001, c);
  for (int i = 0; i < kNumJoints; ++i)
    EXPECT_LE(std::abs(c.torque[i]), p.torque_limit[i] + 1e-9) << "joint " << i;
  EXPECT_LE(std::abs(c.torque[6]), 9.0 + 1e-9);  // wrist limit, not 39
}

TEST(JointImpedance, LeashCapsSpringButNotGravity) {
  Dynamics dyn(URDF_PATH);
  JointImpedanceParams p = static_params();
  p.max_tracking_error = 0.05;
  p.torque_limit.setConstant(1e6);  // isolate the leash
  JointImpedanceMode m(dyn, p);
  JointFeedback enter;
  enter.q = sample_q();
  enter.qd.setZero();
  m.on_enter(enter);
  JointFeedback fb = enter;
  fb.q[0] -= 1.0;  // way past the leash
  JointCommand c;
  m.compute(fb, 0.001, c);
  JointVec g;
  dyn.gravity(fb.q, g);
  // Spring saturates at Kq*leash; gravity is untouched (never scaled or clamped).
  EXPECT_NEAR(c.torque[0], g[0] + p.Kq[0] * p.max_tracking_error, 1e-9);
}

TEST(JointImpedance, RampScalesSpringButGravityStaysFull) {
  Dynamics dyn(URDF_PATH);
  JointImpedanceParams p = static_params();
  p.gain_ramp_s = 1.0;
  JointImpedanceMode m(dyn, p);
  JointFeedback enter;
  enter.q = sample_q();
  enter.qd.setZero();
  m.on_enter(enter);
  JointFeedback fb = enter;
  fb.q[1] -= 0.10;
  JointVec g;
  dyn.gravity(fb.q, g);

  JointCommand c0;
  m.compute(fb, 0.25, c0);  // elapsed 0 -> ramp 0
  for (int i = 0; i < kNumJoints; ++i) EXPECT_NEAR(c0.torque[i], g[i], 1e-9);

  JointCommand c1;
  m.compute(fb, 0.25, c1);  // elapsed 0.25 -> ramp 0.25
  EXPECT_NEAR(c1.torque[1], g[1] + 0.25 * p.Kq[1] * 0.10, 1e-7);
}

TEST(JointImpedance, ReferenceSpeedLimitBoundsMotionOnTeleportedTarget) {
  Dynamics dyn(URDF_PATH);
  JointImpedanceParams p;
  p.gain_ramp_s = 0.0;
  p.max_ref_speed.setConstant(0.5);  // rad/s
  JointImpedanceMode m(dyn, p);
  JointFeedback fb;
  fb.q = sample_q();
  fb.qd.setZero();
  m.on_enter(fb);
  Pose far = dyn.fk(fb.q);
  far.p += Eigen::Vector3d(0.4, 0.3, -0.2);
  m.set_target(far);

  const JointVec before = m.reference();
  JointCommand c;
  m.compute(fb, 0.001, c);
  const double moved = (m.reference() - before).lpNorm<Eigen::Infinity>();
  EXPECT_GT(moved, 0.0);                  // it did move toward the target
  EXPECT_LE(moved, 0.5 * 0.001 + 1e-12);  // ...but no faster than allowed
}

TEST(JointImpedance, IkLimitsSeededFromUrdf) {
  // The mode must not leave the solver unbounded just because the default params
  // carry infinite limits: driving hard at an unreachable target for 5 s must not
  // walk the reference past a hard stop.
  Dynamics dyn(URDF_PATH);
  JointImpedanceMode m(dyn, JointImpedanceParams{});
  JointVec lo, hi;
  dyn.joint_limits(lo, hi);

  JointFeedback fb;
  fb.q = sample_q();
  fb.qd.setZero();
  m.on_enter(fb);
  Pose far = dyn.fk(fb.q);
  far.p += Eigen::Vector3d(3.0, 3.0, 3.0);
  m.set_target(far);
  for (int k = 0; k < 5000; ++k) {
    JointCommand c;
    m.compute(fb, 0.001, c);
  }

  const JointVec q_ref = m.reference();
  EXPECT_FALSE(q_ref.hasNaN());
  for (int i = 0; i < kNumJoints; ++i) {
    if (std::isfinite(lo[i])) {
      EXPECT_GE(q_ref[i], lo[i] - 1e-6) << "joint " << i;
    }
    if (std::isfinite(hi[i])) {
      EXPECT_LE(q_ref[i], hi[i] + 1e-6) << "joint " << i;
    }
  }
}

TEST(JointImpedance, ContinuousJointErrorTakesShortWayAroundTheWrap) {
  // j3 (index 2) is continuous, and KortexTransport wraps every measured angle to
  // (-pi, pi] (kortex_transport.cpp fill_feedback). So a reference at +3.13 and a
  // measurement at -3.13 are 0.023 rad apart the SHORT way, not 6.26. Reading the
  // raw difference saturates the spring at Kq*leash in a fixed direction, and the
  // joint spins continuously -- every wrap reasserts the same error.
  Dynamics dyn(URDF_PATH);
  JointImpedanceParams p = static_params();
  p.torque_limit.setConstant(1e6);  // isolate the spring from the clamp
  JointImpedanceMode m(dyn, p);
  JointFeedback enter;
  enter.q = sample_q();
  enter.q[2] = 3.13;
  enter.qd.setZero();
  m.on_enter(enter);  // q_d[2] := 3.13

  JointFeedback fb = enter;
  fb.q[2] = -3.13;  // joint crossed the wrap boundary
  JointCommand c;
  m.compute(fb, 0.001, c);

  JointVec g;
  dyn.gravity(fb.q, g);
  const double spring = c.torque[2] - g[2];
  const double true_err = wrap_to_pi(3.13 - (-3.13));  // = -0.0232 rad
  EXPECT_LT(spring, 0.0) << "spring must push the SHORT way, not saturate forward";
  EXPECT_NEAR(spring, p.Kq[2] * true_err, 1e-9);
}

TEST(JointImpedance, JointTargetOnTheFarWrapBranchDoesNotMarchTheReference) {
  // GoTo-under-impedance feeds plan samples through set_target(JointVec) in the
  // PLANNER'S convention. Home has j3 = pi, exactly on the wrap boundary: the
  // plan says +3.142 while the wrapped reference reads -3.141 -- the same
  // angle. The rate limiter must fold that step; clamping the raw ~2*pi
  // difference instead walks the reference around the circle at max_ref_speed
  // and the joint physically spins the long way until the divergence guard
  // aborts (seen on the arm 2026-10-06). A realistic max_ref_speed matters
  // here: with a huge one the whole 2*pi step passes the clamp and the
  // re-wrap below hides the bug.
  Dynamics dyn(URDF_PATH);
  JointImpedanceParams p = static_params();
  p.max_ref_speed.setConstant(1.0);  // rad/s -- max_step 0.001 at 1 kHz
  JointImpedanceMode m(dyn, p);
  JointFeedback fb;
  fb.q = sample_q();
  fb.q[2] = wrap_to_pi(3.142);  // -3.14119, the far branch of +3.142
  fb.qd.setZero();
  m.on_enter(fb);

  JointVec q_cmd = fb.q;
  q_cmd[2] = 3.142;  // identical angle, planner's branch
  m.set_target(q_cmd);

  JointCommand c;
  for (int k = 0; k < 100; ++k) m.compute(fb, 0.001, c);

  // Folded step is ~0: the reference must stay put, not march 100 * 0.001 rad.
  const double moved = wrap_to_pi(m.reference()[2] - fb.q[2]);
  EXPECT_LT(std::abs(moved), 1e-3) << "reference walked the long way around the wrap";
}

TEST(JointImpedance, ContinuousReferenceStaysBounded) {
  // The reference integrates open-loop. On a continuous joint it must not grow
  // without bound, or it drifts arbitrarily far from the wrapped measurement.
  Dynamics dyn(URDF_PATH);
  JointImpedanceParams p;
  p.gain_ramp_s = 0.0;
  p.ik.q_rest = sample_q();
  p.ik.q_rest[2] = 3.14;    // the shipped default: on the boundary
  p.ik.posture_gain = 1.0;  // drive the posture term hard
  JointImpedanceMode m(dyn, p);
  JointFeedback fb;
  fb.q = sample_q();
  fb.qd.setZero();
  m.on_enter(fb);
  m.set_target(dyn.fk(fb.q));  // explicitly exercise posture IK, not entry hold
  for (int k = 0; k < 20000; ++k) {
    JointCommand c;
    m.compute(fb, 0.001, c);
  }

  const JointVec q_ref = m.reference();
  EXPECT_FALSE(q_ref.hasNaN());
  for (int i : {0, 2, 4, 6}) {  // the continuous joints
    EXPECT_LE(std::abs(q_ref[i]), M_PI + 1e-9) << "joint index " << i;
  }
}

TEST(JointImpedance, DampingDerivedFromInertiaAndStiffness) {
  // Dq_i = 2*zeta*sqrt(Kq_i * M_ii(q)). Verified against an independently
  // computed mass matrix, and cross-checked through the actual torque output.
  Dynamics dyn(URDF_PATH);
  JointImpedanceParams p = static_params();
  p.zeta = 0.7;
  JointImpedanceMode m(dyn, p);
  JointFeedback fb;
  fb.q = sample_q();
  fb.qd.setConstant(0.1);
  m.on_enter(fb);  // q_d := fb.q -> spring term is 0
  JointCommand c;
  m.compute(fb, 0.001, c);

  JointMat M;
  dyn.mass_matrix(fb.q, M);
  JointVec g;
  dyn.gravity(fb.q, g);
  for (int i = 0; i < kNumJoints; ++i) {
    const double expected = 2.0 * p.zeta * std::sqrt(p.Kq[i] * M(i, i));
    EXPECT_NEAR(m.last_damping()[i], expected, 1e-12) << "joint " << i;
    // Spring error is zero here, so the torque is exactly gravity minus damping.
    EXPECT_NEAR(c.torque[i], g[i] - expected * fb.qd[i], 1e-9) << "joint " << i;
  }
}

TEST(JointImpedance, DampingTracksConfigurationNotJustGains) {
  // The whole point of deriving damping: a flat Dq cannot be right at more than
  // one configuration. Joint 1's effective inertia swings ~38x between extended
  // and elbow-up, so the applied damping must differ substantially too.
  Dynamics dyn(URDF_PATH);
  JointImpedanceMode m1(dyn, static_params()), m2(dyn, static_params());

  JointFeedback extended;
  extended.q.setZero();
  extended.qd.setConstant(0.1);
  JointFeedback folded;
  folded.qd.setConstant(0.1);
  folded.q << 0.0, 0.26, 3.14, -2.27, 0.0, 0.96, 1.57;

  JointCommand c;
  m1.on_enter(extended);
  m1.compute(extended, 0.001, c);
  m2.on_enter(folded);
  m2.compute(folded, 0.001, c);

  EXPECT_GT(m2.last_damping()[0], 3.0 * m1.last_damping()[0])
      << "damping must follow the configuration, not stay constant";
}

TEST(JointImpedance, ZetaScalesDampingLinearly) {
  Dynamics dyn(URDF_PATH);
  JointImpedanceParams a = static_params();
  a.zeta = 0.5;
  JointImpedanceParams b = static_params();
  b.zeta = 1.0;  // critically damped
  JointImpedanceMode ma(dyn, a), mb(dyn, b);
  JointFeedback fb;
  fb.q = sample_q();
  fb.qd.setConstant(0.1);
  JointCommand c;
  ma.on_enter(fb);
  ma.compute(fb, 0.001, c);
  mb.on_enter(fb);
  mb.compute(fb, 0.001, c);
  for (int i = 0; i < kNumJoints; ++i) {
    EXPECT_NEAR(mb.last_damping()[i], 2.0 * ma.last_damping()[i], 1e-12) << "joint " << i;
  }
}

TEST(JointImpedance, RefSpeedSeededFromUrdfVelocityLimits) {
  // Left at its non-finite default, the reference rate cap must come from the
  // URDF rather than a hand-picked constant: a cap below hand speed accumulates
  // lag that only unwinds when the operator slows down, which reads as mush.
  Dynamics dyn(URDF_PATH);
  JointImpedanceParams p;
  p.gain_ramp_s = 0.0;
  JointImpedanceMode m(dyn, p);
  JointVec v_urdf;
  dyn.velocity_limits(v_urdf);

  JointFeedback fb;
  fb.q = sample_q();
  fb.qd.setZero();
  m.on_enter(fb);
  Pose far = dyn.fk(fb.q);
  far.p += Eigen::Vector3d(1.0, 1.0, 1.0);  // pull hard
  m.set_target(far);

  const double dt = 0.001;
  for (int k = 0; k < 50; ++k) {
    const JointVec before = m.reference();
    JointCommand c;
    m.compute(fb, dt, c);
    const JointVec step = m.reference() - before;
    for (int i = 0; i < kNumJoints; ++i) {
      EXPECT_LE(std::abs(step[i]), v_urdf[i] * dt + 1e-12) << "joint " << i;
    }
  }
  // ...and the cap is the URDF value, not the old hardcoded 1.0 rad/s.
  EXPECT_GT(v_urdf[0], 1.0);
}

// --- Direct joint-target seam (JointTargetSink) -----------------------------

TEST(JointImpedance, JointTargetDrivesReferenceDirectlyBypassingIk) {
  Dynamics dyn(URDF_PATH);
  JointImpedanceMode m(dyn, static_params());
  JointFeedback fb;
  fb.q = sample_q();
  fb.qd.setZero();
  m.on_enter(fb);

  JointVec q_cmd = sample_q();
  q_cmd[0] += 0.05;
  q_cmd[3] -= 0.07;     // small joint move, within the spring leash
  m.set_target(q_cmd);  // JointTargetSink overload -> IK bypassed

  JointCommand c;
  m.compute(fb, 0.001, c);
  // The reference is the commanded joint config EXACTLY — an IK solve of some pose
  // could not reproduce an arbitrary q_cmd like this, so this pins the direct path.
  EXPECT_NEAR((m.reference() - q_cmd).norm(), 0.0, 1e-12);

  // Torque is the joint spring about q_cmd plus gravity (qd = 0, ramp = 1).
  JointVec g;
  dyn.gravity(fb.q, g);
  const JointImpedanceParams p = static_params();
  for (int i = 0; i < kNumJoints; ++i) {
    const double e = std::clamp(q_cmd[i] - fb.q[i], -p.max_tracking_error, p.max_tracking_error);
    EXPECT_NEAR(c.torque[i], g[i] + p.Kq[i] * e, 1e-9) << "joint " << i;
  }
}

TEST(JointImpedance, JointTargetSupersedesPoseTarget) {
  Dynamics dyn(URDF_PATH);
  JointImpedanceMode m(dyn, static_params());
  JointFeedback fb;
  fb.q = sample_q();
  fb.qd.setZero();
  m.on_enter(fb);
  m.set_target(dyn.fk(sample_q()));  // Cartesian target first...
  JointVec q_cmd = sample_q();
  q_cmd[2] += 0.06;
  m.set_target(q_cmd);  // ...then a joint target: latest wins
  JointCommand c;
  m.compute(fb, 0.001, c);
  EXPECT_NEAR((m.reference() - q_cmd).norm(), 0.0, 1e-12);
}

// --- staleness watchdog ------------------------------------------------------

TEST(JointImpedanceMode, StaleTargetFreezesTheReferenceAtMeasuredQ) {
  Dynamics dyn(URDF_PATH);
  JointImpedanceParams p;
  p.max_ref_speed.setConstant(1.0);
  p.cmd_timeout_s = 0.05;
  JointImpedanceMode m(dyn, p);
  JointFeedback fb;
  fb.q.setZero();
  fb.qd.setZero();
  m.on_enter(fb);
  m.set_target(JointVec::Constant(0.5));
  JointCommand out;
  for (int i = 0; i < 10; ++i) m.compute(fb, 0.001, out);  // fresh: reference advances
  EXPECT_GT(m.reference()[0], 0.0);
  for (int i = 0; i < 100; ++i) m.compute(fb, 0.001, out);  // 100 ms with no new command
  EXPECT_NEAR(m.reference()[0], fb.q[0], 1e-9);
}

// --- hold_reference() --------------------------------------------------------

TEST(JointImpedanceMode, HoldReferenceKeepsTheSpringReferenceMidSlew) {
  Dynamics dyn(URDF_PATH);
  JointImpedanceParams p;
  p.max_ref_speed.setConstant(1.0);
  JointImpedanceMode m(dyn, p);
  JointFeedback fb;
  fb.q.setZero();
  fb.qd.setZero();
  m.on_enter(fb);
  m.set_target(JointVec::Constant(0.5));
  JointCommand out;
  for (int i = 0; i < 10; ++i) m.compute(fb, 0.001, out);
  const JointVec held = m.reference();
  ASSERT_GT(held[0], 0.0);
  ASSERT_LT(held[0], 0.5);  // mid-slew, and off the measured joints: the spring is loaded
  m.hold_reference();
  for (int i = 0; i < 50; ++i) {
    m.compute(fb, 0.001, out);
    EXPECT_TRUE(m.reference().isApprox(held)) << "cycle " << i;
  }
  m.set_target(JointVec::Constant(0.5));  // a later target still moves it
  m.compute(fb, 0.001, out);
  EXPECT_GT(m.reference()[0], held[0]);
}

TEST(JointImpedanceMode, HoldReferenceRequestedBeforeEntryIsDiscardedByOnEnter) {
  Dynamics dyn(URDF_PATH);
  JointImpedanceParams p;
  p.max_ref_speed.setConstant(1.0);
  JointImpedanceMode m(dyn, p);
  JointFeedback fb;
  fb.q.setZero();
  fb.qd.setZero();
  m.on_enter(fb);
  m.set_target(JointVec::Constant(0.5));
  JointCommand out;
  for (int i = 0; i < 10; ++i) m.compute(fb, 0.001, out);
  m.hold_reference();
  JointFeedback later = fb;
  later.q.setConstant(0.2);
  m.on_enter(later);
  for (int i = 0; i < 10; ++i) m.compute(later, 0.001, out);
  EXPECT_TRUE(m.reference().isApprox(later.q));
}

TEST(JointImpedanceMode, HoldReferenceThenAStaleWatchdogFreezesAtMeasuredQ) {
  Dynamics dyn(URDF_PATH);
  JointImpedanceParams p;
  p.max_ref_speed.setConstant(1.0);
  p.cmd_timeout_s = 0.05;
  JointImpedanceMode m(dyn, p);
  JointFeedback fb;
  fb.q.setZero();
  fb.qd.setZero();
  m.on_enter(fb);
  m.set_target(JointVec::Constant(0.5));
  JointCommand out;
  for (int i = 0; i < 10; ++i) m.compute(fb, 0.001, out);
  m.hold_reference();
  m.compute(fb, 0.001, out);
  EXPECT_GT(m.reference()[0], 0.0);
  for (int i = 0; i < 100; ++i) m.compute(fb, 0.001, out);  // 100 ms with no new command
  EXPECT_NEAR(m.reference()[0], fb.q[0], 1e-9);
}

TEST(JointImpedanceMode, ZeroTimeoutDisablesTheWatchdog) {
  Dynamics dyn(URDF_PATH);
  JointImpedanceParams p;
  p.max_ref_speed.setConstant(1.0);
  EXPECT_EQ(p.cmd_timeout_s, 0.0);  // default preserves old behaviour
  JointImpedanceMode m(dyn, p);
  JointFeedback fb;
  fb.q.setZero();
  fb.qd.setZero();
  m.on_enter(fb);
  m.set_target(JointVec::Constant(0.5));
  JointCommand out;
  for (int i = 0; i < 500; ++i) m.compute(fb, 0.001, out);
  EXPECT_GT(m.reference()[0], 0.1);  // still tracking; nothing froze
}

TEST(JointImpedanceMode, AStreamedPoseKeepsTheWatchdogFresh) {
  Dynamics dyn(URDF_PATH);
  JointImpedanceParams p;
  p.max_ref_speed.setConstant(1.0);
  p.cmd_timeout_s = 0.05;  // 50 ms deadline
  JointImpedanceMode m(dyn, p);
  JointFeedback fb;
  fb.q.setZero();
  fb.qd.setZero();
  m.on_enter(fb);
  // A pose the arm is NOT already at, so "did the reference move" discriminates.
  const Pose away = dyn.fk(JointVec::Constant(0.2));
  JointCommand out;
  for (int i = 0; i < 200; ++i) {         // 200 ms, well past the deadline
    if (i % 10 == 0) m.set_target(away);  // a pose setpoint every 10 ms
    m.compute(fb, 0.001, out);
  }
  // Had the pose setter failed to bump the watchdog, the reference would have
  // frozen at measured q (zero) after 50 ms. It kept tracking instead.
  EXPECT_GT(std::abs(m.reference()[0]), 1e-3);
}

TEST(JointImpedanceMode, AStreamedPoseThatSTOPSDoesGoStale) {
  Dynamics dyn(URDF_PATH);
  JointImpedanceParams p;
  p.max_ref_speed.setConstant(1.0);
  p.cmd_timeout_s = 0.05;
  JointImpedanceMode m(dyn, p);
  JointFeedback fb;
  fb.q.setZero();
  fb.qd.setZero();
  m.on_enter(fb);
  m.set_target(dyn.fk(JointVec::Constant(0.2)));
  JointCommand out;
  for (int i = 0; i < 10; ++i) m.compute(fb, 0.001, out);  // fresh: advances
  ASSERT_GT(std::abs(m.reference()[0]), 0.0);
  for (int i = 0; i < 100; ++i) m.compute(fb, 0.001, out);  // stream stops
  EXPECT_NEAR(m.reference()[0], fb.q[0], 1e-9);             // frozen at measured q
}

// A freeze must LATCH. Disarming the watchdog is not a command, so it must not
// un-freeze the reference. Before the freeze was latched this test failed hard:
// the freeze steered source_ to the joint path, and once staleness stopped being
// reported compute() resolved a joint target out of a buffer set_target(JointVec)
// had never written -- uninitialised storage, straight through the clamp into
// out.torque. fb.q is deliberately NOT the origin so a zeroed buffer is caught too.
TEST(JointImpedanceMode, DisarmingAfterAFreezeDoesNotResurrectATarget) {
  Dynamics dyn(URDF_PATH);
  JointImpedanceParams p;
  p.max_ref_speed.setConstant(1.0);
  p.cmd_timeout_s = 0.05;
  JointImpedanceMode m(dyn, p);
  JointFeedback fb;
  fb.q.setConstant(0.3);
  fb.qd.setZero();
  m.on_enter(fb);
  // POSE setpoints only: set_target(const JointVec&) is never called here, so the
  // joint target buffer is never written by anyone.
  m.set_target(dyn.fk(JointVec::Constant(0.6)));
  JointCommand out;
  for (int i = 0; i < 200; ++i) m.compute(fb, 0.001, out);  // stream stops -> freeze
  ASSERT_NEAR(m.reference()[0], fb.q[0], 1e-9);

  m.set_command_timeout(0.0);  // session closes: disarm
  for (int i = 0; i < 200; ++i) m.compute(fb, 0.001, out);
  EXPECT_NEAR(m.reference()[0], fb.q[0], 1e-9);  // still frozen at measured q
  for (int i = 0; i < kNumJoints; ++i)
    EXPECT_TRUE(std::isfinite(out.torque[i])) << "non-finite torque on joint " << i;
}

// A fresh command -- and only a fresh command -- releases the latch.
TEST(JointImpedanceMode, AFreshCommandReleasesTheFreeze) {
  Dynamics dyn(URDF_PATH);
  JointImpedanceParams p;
  p.max_ref_speed.setConstant(1.0);
  p.cmd_timeout_s = 0.05;
  JointImpedanceMode m(dyn, p);
  JointFeedback fb;
  fb.q.setZero();
  fb.qd.setZero();
  m.on_enter(fb);
  m.set_target(dyn.fk(JointVec::Constant(0.2)));
  JointCommand out;
  for (int i = 0; i < 200; ++i) m.compute(fb, 0.001, out);  // freeze
  ASSERT_NEAR(m.reference()[0], fb.q[0], 1e-9);
  m.set_target(dyn.fk(JointVec::Constant(0.2)));  // stream resumes
  for (int i = 0; i < 30; ++i) m.compute(fb, 0.001, out);
  EXPECT_GT(std::abs(m.reference()[0]), 1e-6);  // tracking again
}

// ---- v2.0.0 target feedforward: damp the velocity error, not the velocity ----
TEST(JointImpedance, ProfiledTargetCancelsDampingAtReferenceVelocity) {
  Dynamics dyn(URDF_PATH);
  JointImpedanceMode m(dyn, static_params());
  JointFeedback fb;
  fb.q = sample_q();
  const double v = 0.4, dt = 0.001;
  fb.qd.setConstant(v);  // the arm is moving exactly as commanded
  m.on_enter(fb);

  // Position-only target one step ahead: damper fights the motion (-Dq*v).
  JointCommand c_plain;
  m.set_target(JointVec(fb.q.array() + v * dt));
  m.compute(fb, dt, c_plain);
  EXPECT_NEAR(m.last_ref_velocity().norm(), 0.0, 1e-12);  // no profile, no ff

  // Same motion WITH a profile: qd_ref = the COMMANDED rate v, damper ~0.
  m.on_enter(fb);  // reset reference to fb.q
  JointTarget t;
  t.q = JointVec(fb.q.array() + v * dt);
  t.qd = JointVec::Constant(v);  // has_velocity means qd is meaningful
  t.has_velocity = true;
  JointCommand c_ff;
  m.set_joint_target(t);
  m.compute(fb, dt, c_ff);
  for (int i = 0; i < kNumJoints; ++i) EXPECT_NEAR(m.last_ref_velocity()[i], v, 1e-9);
  // The two differ by exactly the damping term Dq*v (same e, same gravity).
  const JointVec Dq = m.last_damping();
  for (int i = 0; i < kNumJoints; ++i)
    EXPECT_NEAR(c_ff.torque[i] - c_plain.torque[i], Dq[i] * v, 1e-6);
}

TEST(JointImpedance, FeedforwardHoldsTheCommandedRateBetweenTargetWrites) {
  // Targets can arrive slower than compute runs (the sampler paces with
  // sleep_for and jitters). The feedforward must damp toward the COMMANDED
  // rate on every cycle; a delta-derived rate is N*qd on the cycle after a
  // write and zero on the other N-1 (review finding).
  Dynamics dyn(URDF_PATH);
  JointImpedanceMode m(dyn, static_params());
  JointFeedback fb;
  fb.q = sample_q();
  fb.qd.setZero();
  m.on_enter(fb);
  JointTarget t;
  t.q = JointVec(fb.q.array() + 0.01);
  t.qd = JointVec::Constant(0.2);
  t.has_velocity = true;
  m.set_joint_target(t);  // ONE write...
  JointCommand c;
  for (int k = 0; k < 5; ++k) {  // ...five cycles
    m.compute(fb, 0.001, c);
    for (int i = 0; i < kNumJoints; ++i)
      EXPECT_NEAR(m.last_ref_velocity()[i], 0.2, 1e-9) << "cycle " << k << " joint " << i;
  }
}

TEST(JointImpedance, RateLimiterBoundsTheFedForwardVelocity) {
  Dynamics dyn(URDF_PATH);
  JointImpedanceParams p = static_params();
  p.max_ref_speed.setConstant(0.5);  // clamp well below the asked-for jump
  JointImpedanceMode m(dyn, p);
  JointFeedback fb;
  fb.q = sample_q();
  fb.qd.setZero();
  m.on_enter(fb);
  JointTarget t;
  t.q = JointVec(fb.q.array() + 1.0);  // teleported target...
  t.qd = JointVec::Constant(1000.0);   // ...with an absurd commanded rate
  t.has_velocity = true;
  JointCommand c;
  m.set_joint_target(t);
  m.compute(fb, 0.001, c);
  // Fed-forward velocity == the clamp, not the 1000 rad/s ask: the feedforward
  // may never describe a motion faster than the reference is allowed to make.
  for (int i = 0; i < kNumJoints; ++i) EXPECT_NEAR(m.last_ref_velocity()[i], 0.5, 1e-9);
}

TEST(JointImpedance, StalenessFreezeZeroesTheFeedforward) {
  Dynamics dyn(URDF_PATH);
  JointImpedanceParams p = static_params();
  p.cmd_timeout_s = 0.01;
  JointImpedanceMode m(dyn, p);
  JointFeedback fb;
  fb.q = sample_q();
  fb.qd.setZero();
  m.on_enter(fb);
  JointTarget t;
  t.q = JointVec(fb.q.array() + 0.3);
  t.qd = JointVec::Constant(0.3);
  t.has_velocity = true;
  m.set_joint_target(t);
  JointCommand c;
  m.compute(fb, 0.001, c);  // fresh: tracking, ff active
  EXPECT_GT(m.last_ref_velocity().norm(), 0.0);
  m.compute(fb, 0.05, c);   // > cmd_timeout_s with no bump: stale
  m.compute(fb, 0.001, c);  // frozen cycle
  EXPECT_NEAR(m.last_ref_velocity().norm(), 0.0, 1e-12);
  JointVec g;
  dyn.gravity(fb.q, g);
  // Frozen at measured q with zero measured velocity: pure gravity hold.
  for (int i = 0; i < kNumJoints; ++i) EXPECT_NEAR(c.torque[i], g[i], 1e-9);
}

// #114: the global speed scale shrinks both the reference rate cap and the
// velocity feedforward clamp to speed_scale * max_ref_speed.
TEST(JointImpedance, SpeedScaleShrinksTheRateCapAndTheFeedforwardClamp) {
  Dynamics dyn(URDF_PATH);
  JointImpedanceParams p = static_params();
  p.max_ref_speed.setConstant(0.5);
  JointImpedanceMode m(dyn, p);
  JointFeedback fb;
  fb.q = sample_q();
  fb.qd.setZero();
  m.on_enter(fb);
  m.set_speed_scale(0.25);
  JointTarget t;
  t.q = JointVec(fb.q.array() + 1.0);  // far: the cap binds
  t.qd = JointVec::Constant(1000.0);   // absurd rate: the clamp binds
  t.has_velocity = true;
  m.set_joint_target(t);
  const JointVec before = m.reference();
  JointCommand c;
  m.compute(fb, 0.001, c);
  for (int i = 0; i < kNumJoints; ++i) {
    double step = m.reference()[i] - before[i];
    EXPECT_NEAR(std::abs(wrap_to_pi(step)), 0.25 * 0.5 * 0.001, 1e-12) << "joint " << i;
    EXPECT_NEAR(m.last_ref_velocity()[i], 0.25 * 0.5, 1e-12) << "joint " << i;
  }
}
