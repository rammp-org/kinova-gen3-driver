// The Supervisor's out-of-limits state, its refusals, recover_joint_limits() and the
// startup jog (design 2026-11-28-arm-fault-recovery). Joint index 3 (joint 4) is
// bounded at +-2.66 in the test URDF.
#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <thread>

#include "fake_backend.h"
#include "kinova_lowlevel/dynamics.h"
#include "kinova_lowlevel/feedback_tap.h"
#include "kinova_lowlevel/interface/joint_limits.h"
#include "kinova_lowlevel/interface/supervisor.h"
#include "kinova_lowlevel/sim_transport.h"
using namespace kinova;
using namespace kinova::interface;
using namespace std::chrono_literals;

namespace {
constexpr int kJ = 3;  // joint 4

JointVec q_with(double q3) {
  JointVec q = JointVec::Constant(0.2);
  q[kJ] = q3;
  return q;
}
JointFeedback feedback(const JointVec& q) {
  JointFeedback f;
  f.q = q;
  return f;
}

// SimTransport (ideal position servo) -> GripperController -> FeedbackTap ->
// RtExecutor + Supervisor + FakeBackend, with an e-stop probe the test drives.
struct Fix {
  Dynamics dyn{URDF_PATH}, pump_dyn{URDF_PATH};
  JointFeedback init;
  SimTransport sim;
  GripperController gc{sim};
  Seqlock<JointFeedback> snap;
  FeedbackTap tap{gc, snap};
  SampleRing ring{1u << 12};
  JointPositionMode pos{dyn};
  JointImpedanceMode imp{dyn};
  JointTorqueMode tau{dyn};
  JointVelocityMode vel{dyn};
  RtExecutor exec{tap, ring, {1000.0, kinova::Pacing::kSleepSpin, {}}};
  FakeBackend be;
  SupervisorDeps deps{&pos, &imp, &tau, &vel, &exec, &snap, &pump_dyn, &be, &be, &gc};
  Supervisor sup{deps};
  std::atomic<bool> estop{false};
  std::atomic<bool> stop{false};
  std::thread rt;
  JointVec lo, hi;

  explicit Fix(const JointVec& q0) : init(feedback(q0)), sim(init) {
    sim.set_position_tracking(true);
    sup.set_estop_probe([this] { return estop.load(); });
    dyn.joint_limits(lo, hi);
  }
  ~Fix() {
    sup.stop();
    stop_rt();
  }
  void run_rt() {
    stop = false;
    rt = std::thread([&] { exec.run(stop); });
  }
  void stop_rt() {
    stop = true;
    if (rt.joinable()) rt.join();
  }
  // Latest measured q; waits for the RT loop's first write (version 0 is the
  // default-constructed feedback, all zeros).
  JointFeedback fb() {
    JointFeedback out;
    while (snap.version() == 0 || !snap.load(out)) std::this_thread::sleep_for(100us);
    return out;
  }
  JointVec q() { return fb().q; }
  bool wait_state(JointLimitsState s, std::chrono::milliseconds timeout) {
    const auto end = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < end) {
      if (sup.joint_limits_status().state == s) return true;
      std::this_thread::sleep_for(1ms);
    }
    return sup.joint_limits_status().state == s;
  }
};

TrajectoryGoal position_goal(const JointVec& from) {
  TrajectoryGoal g;
  g.control_mode = ControlModeKind::kPosition;
  g.preemption = Preemption::kLatestWins;
  g.trajectory.points.push_back({from, 0.0});
  g.trajectory.points.push_back({from, 0.5});
  return g;
}

// Polls measured q every 1 ms until `done` or the timeout and checks the recovery
// envelope: joints other than kJ never move, kJ moves monotonically toward `inward`
// (+1 for a lower-limit recovery), and no 50-cycle window is faster than the bound.
// Windows are timed by the RT loop's frame counter (1 ms per frame), not this
// thread's clock: a snapshot can be a cycle old at either end of a poll.
struct Envelope {
  bool ok = true;
  std::string why;
};
Envelope watch(Fix& f, const JointVec& q0, double inward, std::function<bool()> done,
               std::chrono::milliseconds timeout) {
  Envelope e;
  const auto end = std::chrono::steady_clock::now() + timeout;
  JointVec prev = q0;
  JointFeedback win = f.fb();
  while (std::chrono::steady_clock::now() < end && !done()) {
    std::this_thread::sleep_for(1ms);
    const JointFeedback now = f.fb();
    const JointVec& q = now.q;
    for (int i = 0; i < kNumJoints; ++i)
      if (i != kJ && std::abs(q[i] - q0[i]) > 1e-9) {
        e.ok = false;
        e.why = "joint index " + std::to_string(i) + " moved";
      }
    if ((q[kJ] - prev[kJ]) * inward < -1e-9) {
      e.ok = false;
      e.why = "joint 4 moved outward";
    }
    if (now.frame_id >= win.frame_id + 50) {
      const double dt = 0.001 * double(now.frame_id - win.frame_id);
      const double v = std::abs(q[kJ] - win.q[kJ]) / dt;
      if (v > kRecoverySpeed * 1.05) {
        e.ok = false;
        e.why = "joint 4 faster than the recovery bound: " + std::to_string(v) + " rad/s";
      }
      win = now;
    }
    prev = q;
  }
  return e;
}
}  // namespace

TEST(JointLimitsSupervisor, LargeOffsetRefusesGoalsAndStreamsNotGripper) {
  Fix f(q_with(-2.86));
  f.sup.start();
  f.run_rt();
  ASSERT_TRUE(f.wait_state(JointLimitsState::kOutOfLimits, 500ms));
  const JointLimitsStatus st = f.sup.joint_limits_status();
  EXPECT_EQ(st.message, "joint 4 is 0.200 rad past its lower limit; call /recover_joint_limits");
  EXPECT_NEAR(st.overshoot[kJ], -0.20, 1e-6);

  EXPECT_EQ(f.sup.on_trajectory_goal(position_goal(f.q())), GoalResponse::kReject);
  StreamOpenRequest r;
  r.timeout_s = 0.5;
  const StreamOpenResult so = f.sup.on_stream_open(r);
  EXPECT_FALSE(so.accepted);
  EXPECT_EQ(so.error_code, result_code::kStreamRejected);
  EXPECT_EQ(so.message, st.message);

  GripperSetpoint g;
  g.command.position = 0.7f;
  f.sup.on_gripper_setpoint(g);
  std::this_thread::sleep_for(500ms);
  EXPECT_NEAR(f.q()[kJ], -2.86, 1e-9) << "no jog for 0.20 rad, and no jump";
  f.sup.stop();
  f.stop_rt();
  EXPECT_TRUE(f.sim.last_command().gripper.active) << "gripper setpoints stay accepted";
  EXPECT_NEAR(f.sim.last_command().gripper.position, 0.7f, 1e-6f);
}

TEST(JointLimitsSupervisor, RecoverMovesOnlyOffendersWithinSpeedEndsWithin) {
  Fix f(q_with(-2.86));
  f.sup.start();
  f.run_rt();
  ASSERT_TRUE(f.wait_state(JointLimitsState::kOutOfLimits, 500ms));
  const JointVec q0 = f.q();
  const RecoverResult rr = f.sup.recover_joint_limits();
  ASSERT_TRUE(rr.accepted) << rr.message;
  EXPECT_EQ(rr.message, "moving joint 4 back inside its limits");
  EXPECT_EQ(f.sup.joint_limits_status().state, JointLimitsState::kRecovering);
  // A goal is refused while the recovery runs.
  EXPECT_EQ(f.sup.on_trajectory_goal(position_goal(q0)), GoalResponse::kReject);
  const Envelope e = watch(
      f, q0, +1.0,
      [&] { return f.sup.joint_limits_status().state != JointLimitsState::kRecovering; }, 6000ms);
  EXPECT_TRUE(e.ok) << e.why;
  const JointLimitsStatus st = f.sup.joint_limits_status();
  EXPECT_EQ(st.state, JointLimitsState::kWithin) << st.message;
  EXPECT_EQ(st.recoveries_done, 1u);
  EXPECT_EQ(st.message, "");
  EXPECT_NEAR(f.q()[kJ], f.lo[kJ] + kRecoveryMargin, 1e-3);
  EXPECT_EQ(f.be.result_count(), 0u) << "the recovery is not a client goal";
  EXPECT_EQ(f.sup.on_trajectory_goal(position_goal(f.q())), GoalResponse::kAccept);
}

TEST(JointLimitsSupervisor, RecoverRefusedWhenNothingToDo) {
  Fix f(q_with(0.0));
  f.sup.start();
  f.run_rt();
  std::this_thread::sleep_for(100ms);
  const RecoverResult rr = f.sup.recover_joint_limits();
  EXPECT_FALSE(rr.accepted);
  EXPECT_EQ(rr.message, "nothing to recover: every joint is within its limits");
}

TEST(JointLimitsSupervisor, RecoverRefusedWhileEstopped) {
  Fix f(q_with(-2.86));
  f.sup.start();
  f.run_rt();
  ASSERT_TRUE(f.wait_state(JointLimitsState::kOutOfLimits, 500ms));
  f.estop = true;
  const RecoverResult rr = f.sup.recover_joint_limits();
  EXPECT_FALSE(rr.accepted);
  EXPECT_EQ(rr.message, "e-stop engaged");
  std::this_thread::sleep_for(300ms);
  EXPECT_EQ(f.sup.joint_limits_status().state, JointLimitsState::kOutOfLimits);
  EXPECT_NEAR(f.q()[kJ], -2.86, 1e-9);
}

TEST(JointLimitsSupervisor, RecoverFromImpedanceHoldNoStep) {
  Fix f(q_with(-2.86));
  f.sup.start();
  // Before the RT loop runs there is no fresh feedback, so the first check has not
  // happened and the open is admitted: it leaves an impedance request pending.
  StreamOpenRequest r;
  r.control_mode = ControlModeKind::kImpedance;
  r.timeout_s = 0.5;
  ASSERT_TRUE(f.sup.on_stream_open(r).accepted);
  f.sup.on_stream_close({});
  f.run_rt();
  ASSERT_TRUE(f.wait_state(JointLimitsState::kOutOfLimits, 500ms));
  std::this_thread::sleep_for(50ms);
  ASSERT_EQ(f.sim.last_command().mode, ActuatorMode::kTorque) << "idle hold is impedance";
  const JointVec q0 = f.q();
  ASSERT_TRUE(f.sup.recover_joint_limits().accepted);
  // Through the impedance -> position switch: never outward, never a step.
  double prev = q0[kJ];
  const auto end = std::chrono::steady_clock::now() + 7000ms;
  while (std::chrono::steady_clock::now() < end &&
         f.sup.joint_limits_status().state == JointLimitsState::kRecovering) {
    const double q = f.q()[kJ];
    ASSERT_GE(q, q0[kJ] - 1e-9) << "moved outward";
    ASSERT_LE(std::abs(q - prev), 0.002) << "stepped";
    prev = q;
    std::this_thread::sleep_for(1ms);
  }
  EXPECT_EQ(f.sup.joint_limits_status().state, JointLimitsState::kWithin);
}

TEST(JointLimitsSupervisor, HaltDuringRecoveryEndsIt) {
  Fix f(q_with(-2.86));
  f.sup.start();
  f.run_rt();
  ASSERT_TRUE(f.wait_state(JointLimitsState::kOutOfLimits, 500ms));
  ASSERT_TRUE(f.sup.recover_joint_limits().accepted);
  std::this_thread::sleep_for(800ms);
  f.sup.on_halt(HaltReason::kOperatorRequest);
  ASSERT_TRUE(f.wait_state(JointLimitsState::kOutOfLimits, 300ms));
  const JointLimitsStatus st = f.sup.joint_limits_status();
  EXPECT_EQ(st.recoveries_done, 1u);
  EXPECT_GT(st.overshoot[kJ], -0.20) << "the overshoot is re-measured, not the old one";
  const double q = f.q()[kJ];
  std::this_thread::sleep_for(300ms);
  // The halt holds at the measured q it read, which can trail the reference by a cycle.
  EXPECT_NEAR(f.q()[kJ], q, 1e-3) << "nothing moves after the halt";
  EXPECT_EQ(f.be.result_count(), 0u);
}

TEST(JointLimitsSupervisor, CancelDoesNotStopRecovery) {
  Fix f(q_with(-2.76));
  f.estop = true;  // keeps the startup jog out of this test
  f.sup.start();
  f.run_rt();
  ASSERT_TRUE(f.wait_state(JointLimitsState::kOutOfLimits, 500ms));
  f.estop = false;
  ASSERT_TRUE(f.sup.recover_joint_limits().accepted);
  std::this_thread::sleep_for(300ms);
  CancelRequest c;
  f.sup.on_trajectory_cancel(c);
  EXPECT_TRUE(f.wait_state(JointLimitsState::kWithin, 4000ms));
  EXPECT_EQ(f.be.result_count(), 0u);
}

TEST(JointLimitsSupervisor, ReturnToIdleOutOfLimits) {
  Fix f(q_with(0.0));
  f.sup.start();
  f.run_rt();
  std::this_thread::sleep_for(100ms);
  ASSERT_EQ(f.sup.joint_limits_status().state, JointLimitsState::kWithin);
  StreamOpenRequest r;
  r.timeout_s = 0.5;
  ASSERT_TRUE(f.sup.on_stream_open(r).accepted);
  // Push the joint out underneath the stream (RT stopped, so no race on the sim),
  // and restart the loop in position mode: each run() starts with no mode.
  f.stop_rt();
  f.sim.set_joint_positions(q_with(-2.86));
  f.exec.request_mode(&f.pos);
  f.run_rt();
  f.sup.on_stream_close({});  // back to the idle hold: checked again
  EXPECT_TRUE(f.wait_state(JointLimitsState::kOutOfLimits, 500ms));
}

// --- The startup jog: first connect only, <= 0.15 rad, never while e-stopped. ---

TEST(JointLimitsSupervisor, StartupJogFixesSmallOffset) {
  Fix f(q_with(-2.76));
  f.sup.start();
  f.run_rt();
  const JointVec q0 = f.q();
  const Envelope e =
      watch(f, q0, +1.0, [&] { return f.sup.joint_limits_status().recoveries_done == 1; }, 4000ms);
  EXPECT_TRUE(e.ok) << e.why;
  const JointLimitsStatus st = f.sup.joint_limits_status();
  EXPECT_EQ(st.state, JointLimitsState::kWithin) << st.message;
  EXPECT_EQ(st.recoveries_done, 1u);
  EXPECT_NEAR(f.q()[kJ], f.lo[kJ] + kRecoveryMargin, 1e-3);
}

TEST(JointLimitsSupervisor, StartupJogSkippedForLargeOffset) {
  Fix f(q_with(-2.86));
  f.sup.start();
  f.run_rt();
  std::this_thread::sleep_for(1000ms);
  EXPECT_EQ(f.sup.joint_limits_status().state, JointLimitsState::kOutOfLimits);
  EXPECT_NEAR(f.q()[kJ], -2.86, 1e-9);
}

TEST(JointLimitsSupervisor, StartupJogSkippedWhileEstopped) {
  Fix f(q_with(-2.76));
  f.estop = true;
  f.sup.start();
  f.run_rt();
  std::this_thread::sleep_for(1000ms);
  EXPECT_EQ(f.sup.joint_limits_status().state, JointLimitsState::kOutOfLimits);
  f.estop = false;  // a clear does not bring the jog back: the button covers it
  std::this_thread::sleep_for(500ms);
  EXPECT_EQ(f.sup.joint_limits_status().state, JointLimitsState::kOutOfLimits);
  EXPECT_NEAR(f.q()[kJ], -2.76, 1e-9);
}

TEST(JointLimitsSupervisor, NoJogAfterReconnect) {
  Fix f(q_with(0.0));
  f.sup.start();
  f.run_rt();
  std::this_thread::sleep_for(100ms);  // the first check runs, within limits
  f.stop_rt();
  f.sup.on_link_state(LinkState::kConnecting);
  f.sim.set_joint_positions(q_with(-2.76));
  f.sup.on_link_state(LinkState::kRunning);
  f.run_rt();
  ASSERT_TRUE(f.wait_state(JointLimitsState::kOutOfLimits, 500ms));
  std::this_thread::sleep_for(1000ms);
  EXPECT_EQ(f.sup.joint_limits_status().state, JointLimitsState::kOutOfLimits);
  EXPECT_NEAR(f.q()[kJ], -2.76, 1e-9);
}

TEST(JointLimitsSupervisor, NoJogAfterFaultClear) {
  Fix f(q_with(-2.76));
  f.sup.start();
  f.sup.on_link_state(LinkState::kFaulted);  // the arm was faulted at first connect
  f.sup.on_link_state(LinkState::kRunning);  // and /clear_faults brought it up
  f.run_rt();
  ASSERT_TRUE(f.wait_state(JointLimitsState::kOutOfLimits, 500ms));
  std::this_thread::sleep_for(1000ms);
  EXPECT_EQ(f.sup.joint_limits_status().state, JointLimitsState::kOutOfLimits);
  EXPECT_NEAR(f.q()[kJ], -2.76, 1e-9);
}

// The state lags a run start by a few ms (the check waits for fresh feedback). In
// that gap the refusals read measured q directly, so nothing starts with a joint out.
// Here the sampler never runs (no start()), so the state never leaves kWithin.
TEST(JointLimitsSupervisor, RefusedOnMeasuredQBeforeTheFirstCheck) {
  Fix f(q_with(-2.86));
  JointFeedback fb;
  f.tap.receive(fb);  // publishes the measured q into the snapshot
  ASSERT_EQ(f.sup.joint_limits_status().state, JointLimitsState::kWithin);
  const std::string why =
      "joint 4 is 0.200 rad past its lower limit; call /recover_joint_limits";
  EXPECT_EQ(f.sup.on_trajectory_goal(position_goal(fb.q)), GoalResponse::kReject);
  StreamOpenRequest r;
  r.timeout_s = 0.5;
  const StreamOpenResult so = f.sup.on_stream_open(r);
  EXPECT_FALSE(so.accepted);
  EXPECT_EQ(so.message, why);
}
