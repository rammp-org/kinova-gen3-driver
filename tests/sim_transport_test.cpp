#include "kinova_lowlevel/sim_transport.h"

#include <gtest/gtest.h>

#include "kinova_lowlevel/feedback_tap.h"
using namespace kinova;
TEST(SimTransport, EchoesStateAndAdvancesFrame) {
  JointFeedback init;
  init.q.setConstant(0.1);
  SimTransport t(init);
  t.connect();
  t.set_servoing_low_level();
  JointCommand c;
  c.mode = ActuatorMode::kTorque;
  JointFeedback fb;
  t.exchange(c, fb);
  EXPECT_NEAR(fb.q[0], 0.1, 1e-9);
  uint64_t f0 = fb.frame_id;
  t.exchange(c, fb);
  EXPECT_GT(fb.frame_id, f0);
}
TEST(SimTransport, SendReceiveRoundTrips) {
  JointFeedback init;
  init.q.setZero();
  SimTransport t(init);
  t.connect();
  JointCommand c;
  c.torque.setConstant(1.0);
  t.send(c);
  JointFeedback fb;
  t.receive(fb);
  EXPECT_TRUE(fb.q.allFinite());
}
// SimTransport has no fault concept, so it inherits Transport's default-no-op
// clear_faults(). The teleop server calls clear_faults() on whatever Transport
// it holds; this guards that the sim path is a safe no-op (no throw, state
// unchanged) so protocol bring-up under --sim never trips on it.
TEST(SimTransport, ClearFaultsIsNoOp) {
  JointFeedback init;
  SimTransport t(init);
  Transport& base = t;  // call through the base interface
  EXPECT_NO_THROW(base.clear_faults());
}

TEST(SimTransport, EchoesGripperWhenActive) {
  JointFeedback init;
  SimTransport t(init);
  t.connect();
  JointCommand c;
  c.gripper.position = 0.42f;
  c.gripper.active = true;
  JointFeedback fb;
  t.exchange(c, fb);
  EXPECT_NEAR(fb.gripper.position, 0.42f, 1e-6f);
}

TEST(SimTransport, LeavesGripperUntouchedWhenInactive) {
  JointFeedback init;
  init.gripper.position = 0.7f;  // pre-existing measured position
  SimTransport t(init);
  t.connect();
  JointCommand c;
  c.gripper.position = 0.1f;
  c.gripper.active = false;  // no gripper intent
  JointFeedback fb;
  t.exchange(c, fb);
  EXPECT_NEAR(fb.gripper.position, 0.7f, 1e-6f);  // unchanged
}

TEST(SimTransport, SendEchoesGripperToReceive) {
  JointFeedback init;
  SimTransport t(init);
  t.connect();
  JointCommand c;
  c.gripper.position = 0.33f;
  c.gripper.active = true;
  t.send(c);
  JointFeedback fb;
  t.receive(fb);
  EXPECT_NEAR(fb.gripper.position, 0.33f, 1e-6f);
}

TEST(GripperTypes, CommandDefaultsMatchTodaysHardcodedConstants) {
  // speed 1.0 and force 0.5 ARE the old kGripperVelocityPct=100 / kGripperForcePct=50.
  // A caller that sets only position must produce what the driver sent before this change.
  GripperCommand c;
  EXPECT_FLOAT_EQ(c.position, 0.0f);
  EXPECT_FLOAT_EQ(c.speed, 1.0f);
  EXPECT_FLOAT_EQ(c.force, 0.5f);
  EXPECT_FALSE(c.active);
}

TEST(GripperTypes, FeedbackDefaultsToAbsentRatherThanOpen) {
  // present=false is the whole point: position 0 with no gripper attached must not
  // be indistinguishable from an attached, fully-open gripper.
  GripperFeedback f;
  EXPECT_FALSE(f.present);
  EXPECT_FLOAT_EQ(f.position, 0.0f);
  EXPECT_FLOAT_EQ(f.effort, 0.0f);
  EXPECT_FLOAT_EQ(f.current, 0.0f);
}

TEST(SimTransport, GripperApproachesTheTargetRatherThanTeleporting) {
  JointFeedback init;
  SimTransport t(init);
  t.connect();
  t.set_gripper_lag(0.25f);  // closes 25% of the remaining gap per cycle
  JointCommand c;
  c.gripper.position = 1.0f;
  c.gripper.active = true;
  JointFeedback fb;
  t.exchange(c, fb);
  EXPECT_NEAR(fb.gripper.position, 0.25f, 1e-5f);
  t.exchange(c, fb);
  EXPECT_NEAR(fb.gripper.position, 0.4375f, 1e-5f);  // 0.25 + 0.75*0.25
}

TEST(SimTransport, GripperSettlesExactlyOnTheCommandedTarget) {
  JointFeedback init;
  SimTransport t(init);
  t.connect();
  t.set_gripper_lag(1.0f);  // reach the target immediately
  JointCommand c;
  c.gripper.position = 0.6f;
  c.gripper.active = true;
  JointFeedback fb;
  t.exchange(c, fb);  // moves 0 -> 0.6
  t.exchange(c, fb);  // already there
  EXPECT_NEAR(fb.gripper.position, 0.6f, 1e-6f);
  t.exchange(c, fb);
  EXPECT_NEAR(fb.gripper.position, 0.6f, 1e-6f);  // and stays there
}

TEST(SimTransport, ABlockedGripperStallsShortOfTheTargetAndLoadsUp) {
  JointFeedback init;
  SimTransport t(init);
  t.connect();
  t.set_gripper_lag(0.5f);
  t.set_gripper_blocked_at(0.4f);  // an object stops the fingers here
  JointCommand c;
  c.gripper.position = 1.0f;  // ask for fully closed
  c.gripper.active = true;
  c.gripper.force = 0.8f;
  JointFeedback fb;
  for (int i = 0; i < 20; ++i) t.exchange(c, fb);
  EXPECT_NEAR(fb.gripper.position, 0.4f, 1e-5f);  // stopped by the object
  EXPECT_NEAR(fb.gripper.effort, 0.8f, 1e-5f);    // sim's model: loaded to the commanded cap
                                                  // (hardware settles to ~0.05 instead, see
                                                  // GripperFeedback::effort)
}

TEST(SimTransport, AnObjectPresentButUncommandedTargetDoesNotLoadEffort) {
  // An object exists further along, but the commanded target never reaches it --
  // the fingers should settle on the commanded target, untouched, with zero effort.
  JointFeedback init;
  SimTransport t(init);
  t.connect();
  t.set_gripper_lag(0.5f);
  t.set_gripper_blocked_at(0.4f);  // an object exists, but...
  JointCommand c;
  c.gripper.position = 0.2f;  // ...we never ask to close past it
  c.gripper.active = true;
  c.gripper.force = 0.8f;
  JointFeedback fb;
  for (int i = 0; i < 20; ++i) t.exchange(c, fb);
  EXPECT_NEAR(fb.gripper.position, 0.2f, 1e-5f);  // reached the commanded target
  EXPECT_NEAR(fb.gripper.effort, 0.0f, 1e-6f);    // never touched the object
}

TEST(SimTransport, ReportsTheGripperAsPresent) {
  JointFeedback init;
  SimTransport t(init);
  t.connect();
  JointCommand c;
  JointFeedback fb;
  t.exchange(c, fb);
  EXPECT_TRUE(fb.gripper.present);  // the sim always has one
}

// Fault-injection knobs ArmLink's tests drive (never-crash design).
TEST(SimTransport, InjectedFaultShowsInFeedbackAndQuery) {
  SimTransport t(JointFeedback{});
  JointCommand c;
  JointFeedback fb;
  t.set_arm_fault(true);
  t.exchange(c, fb);
  EXPECT_TRUE(fb.fault);
  EXPECT_TRUE(t.arm_in_fault());
  t.clear_faults();
  t.exchange(c, fb);
  EXPECT_FALSE(fb.fault);
  EXPECT_FALSE(t.arm_in_fault());
  EXPECT_EQ(t.clears.load(), 1);
}
TEST(SimTransport, StickyFaultSurvivesClear) {
  SimTransport t(JointFeedback{});
  t.set_arm_fault(true);
  t.set_fault_sticky(true);
  t.clear_faults();
  EXPECT_TRUE(t.arm_in_fault());
}
TEST(SimTransport, FailConnectsThrowsThenSucceeds) {
  SimTransport t(JointFeedback{});
  t.fail_connects(2);
  EXPECT_THROW(t.connect(), std::runtime_error);
  EXPECT_THROW(t.connect(), std::runtime_error);
  EXPECT_NO_THROW(t.connect());
  EXPECT_EQ(t.connects.load(), 3);
}
TEST(SimTransport, LowLevelFeedbackKnob) {
  SimTransport t(JointFeedback{});
  JointCommand c;
  JointFeedback fb;
  t.exchange(c, fb);
  EXPECT_TRUE(fb.low_level);
  t.set_low_level_feedback(false);
  t.exchange(c, fb);
  EXPECT_FALSE(fb.low_level);
}
TEST(SimTransport, FailHealthThrowsTimeouts) {
  SimTransport t(JointFeedback{});
  t.fail_health(1);
  EXPECT_THROW(t.arm_in_fault(), TransportTimeout);
  EXPECT_FALSE(t.arm_in_fault());
}
TEST(SimTransport, ThrowOnExchangeHookRuns) {
  SimTransport t(JointFeedback{});
  t.throw_on_exchange([] { throw ArmRejected("sim: rejected"); });
  JointCommand c;
  JointFeedback fb;
  EXPECT_THROW(t.exchange(c, fb), ArmRejected);
  t.throw_on_exchange(nullptr);
  EXPECT_NO_THROW(t.exchange(c, fb));
}

TEST(SimTransport, ExternalTorqueSubtractsFromReportedTau) {
  JointFeedback init;
  init.tau.setConstant(3.0);
  SimTransport t(init);
  JointVec ext = JointVec::Zero();
  ext[1] = 6.0;
  t.set_external_torque(ext);

  JointCommand pos;
  pos.mode = ActuatorMode::kPosition;
  JointFeedback fb;
  t.exchange(pos, fb);  // position mode keeps the seeded tau
  EXPECT_DOUBLE_EQ(fb.tau[0], 3.0);
  EXPECT_DOUBLE_EQ(fb.tau[1], 3.0 - 6.0);

  JointCommand trq;  // kTorque: tau echoes the command
  trq.torque.setConstant(1.0);
  t.exchange(trq, fb);
  EXPECT_DOUBLE_EQ(fb.tau[0], 1.0);
  EXPECT_DOUBLE_EQ(fb.tau[1], 1.0 - 6.0);

  t.set_external_torque(JointVec::Zero());
  t.receive(fb);
  EXPECT_DOUBLE_EQ(fb.tau[1], 1.0);
}

TEST(SimTransport, GravityModelReportsGravityInPositionMode) {
  JointFeedback init;
  init.q << 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7;
  SimTransport t(init);
  t.set_gravity_model([](const JointVec& q, JointVec& tau) { tau = 10.0 * q; });
  JointFeedback fb;

  JointCommand seed;  // kTorque, zero torque: echoed as before
  t.exchange(seed, fb);
  EXPECT_TRUE(fb.tau.isZero());

  JointCommand pos;
  pos.mode = ActuatorMode::kPosition;
  t.exchange(pos, fb);
  EXPECT_TRUE(fb.tau.isApprox(10.0 * init.q));

  JointCommand vel;
  vel.mode = ActuatorMode::kVelocity;
  JointVec ext = JointVec::Zero();
  ext[1] = 6.0;
  t.set_external_torque(ext);
  t.exchange(vel, fb);
  EXPECT_TRUE(fb.tau.isApprox(10.0 * init.q - ext));
}

// Base IMU pass-through (held-object stabilization). At rest the sim reports
// gravity along the base's up axis, in the sign KORTEX is expected to use
// (to be confirmed on the arm by apps/base_imu_check): accel = (0, 0, -9.81).
TEST(SimTransport, BaseImuDefaultsToRest) {
  SimTransport t(JointFeedback{});
  JointCommand c;
  JointFeedback fb;
  t.exchange(c, fb);
  EXPECT_TRUE(fb.base_imu.valid);
  EXPECT_DOUBLE_EQ(fb.base_imu.accel.x(), 0.0);
  EXPECT_DOUBLE_EQ(fb.base_imu.accel.y(), 0.0);
  EXPECT_DOUBLE_EQ(fb.base_imu.accel.z(), SimTransport::kRestAccelZ);
  EXPECT_TRUE(fb.base_imu.gyro.isZero());
}

TEST(SimTransport, BaseImuInjectionReachesFeedbackAndSnapshot) {
  SimTransport t(JointFeedback{});
  Seqlock<JointFeedback> snap;
  FeedbackTap tap(t, snap);
  BaseImu imu;
  imu.accel = Eigen::Vector3d(1.5, -0.25, -9.7);
  imu.gyro = Eigen::Vector3d(0.01, 0.02, -0.03);
  imu.valid = true;
  t.set_base_imu(imu);
  JointCommand c;
  JointFeedback fb;
  tap.exchange(c, fb);
  EXPECT_TRUE(fb.base_imu.accel.isApprox(imu.accel));
  EXPECT_TRUE(fb.base_imu.gyro.isApprox(imu.gyro));
  JointFeedback snapped;
  ASSERT_TRUE(snap.load(snapped));
  EXPECT_TRUE(snapped.base_imu.valid);
  EXPECT_TRUE(snapped.base_imu.accel.isApprox(imu.accel));
  // receive() reports it too (send/receive split path).
  imu.valid = false;
  t.set_base_imu(imu);
  t.receive(fb);
  EXPECT_FALSE(fb.base_imu.valid);
}
