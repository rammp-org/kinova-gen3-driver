// The Supervisor's out-of-limits state, its refusals, recover_joint_limits() and the
// startup jog (design 2026-11-28-arm-fault-recovery). Joint index 3 (joint 4) is
// bounded at +-2.66 in the test URDF.
#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <thread>

#include "fake_backend.h"
#include "kinova_lowlevel/arm_link.h"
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

// An obstruction on joint 4, between the driver and the sim's ideal position servo:
// while `at` is set, a position command further inward (+) than it stops there, so
// the joint stays put however far the reference runs ahead, and goes wherever the
// command says the cycle the wall is taken away. Atomic: flipped while the loop runs.
struct Wall : Transport {
  explicit Wall(Transport& in) : inner(in) {}
  void put(double q) { at.store(q); }
  void remove() { at.store(std::numeric_limits<double>::quiet_NaN()); }
  JointCommand blocked(const JointCommand& c) const {
    JointCommand out = c;
    const double w = at.load();
    if (!std::isnan(w) && c.mode == ActuatorMode::kPosition)
      out.position[kJ] = std::min(out.position[kJ], w);
    return out;
  }
  void connect() override { inner.connect(); }
  void set_servoing_low_level() override { inner.set_servoing_low_level(); }
  void set_actuator_modes(const ActuatorModes& m, const JointCommand* hold) override {
    if (!hold) return inner.set_actuator_modes(m, nullptr);
    const JointCommand h = blocked(*hold);
    inner.set_actuator_modes(m, &h);
  }
  void exchange(const JointCommand& c, JointFeedback& fb) override {
    inner.exchange(blocked(c), fb);
  }
  void send(const JointCommand& c) override { inner.send(blocked(c)); }
  void receive(JointFeedback& fb) override { inner.receive(fb); }
  void safe_shutdown() override { inner.safe_shutdown(); }
  void release_low_level() override { inner.release_low_level(); }
  bool arm_in_fault() override { return inner.arm_in_fault(); }
  void clear_faults() override { inner.clear_faults(); }
  Transport& inner;
  std::atomic<double> at{std::numeric_limits<double>::quiet_NaN()};
};

// SimTransport (ideal position servo) -> Wall -> GripperController -> FeedbackTap ->
// RtExecutor + Supervisor + FakeBackend, with an e-stop probe the test drives.
struct Fix {
  Dynamics dyn{URDF_PATH}, pump_dyn{URDF_PATH};
  JointFeedback init;
  SimTransport sim;
  Wall wall{sim};
  GripperController gc{wall};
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
  // Joint 4 stays within `tol` of `at` for `span`, polled every 1 ms.
  bool stays(double at, double tol, std::chrono::milliseconds span) {
    const auto end = std::chrono::steady_clock::now() + span;
    while (std::chrono::steady_clock::now() < end) {
      if (std::abs(q()[kJ] - at) > tol) return false;
      std::this_thread::sleep_for(1ms);
    }
    return true;
  }
  // This run's feedback has been checked against the limits.
  bool wait_checked(bool want, std::chrono::milliseconds timeout) {
    const auto end = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < end) {
      if (sup.joint_limits_status().checked == want) return true;
      std::this_thread::sleep_for(1ms);
    }
    return sup.joint_limits_status().checked == want;
  }
  // One feedback frame into the snapshot, for tests that run no RT loop.
  void feed() {
    JointFeedback out;
    tap.receive(out);
  }
  bool wait_recoveries(uint64_t n, std::chrono::milliseconds timeout) {
    const auto end = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < end) {
      if (sup.joint_limits_status().recoveries_done == n) return true;
      std::this_thread::sleep_for(1ms);
    }
    return sup.joint_limits_status().recoveries_done == n;
  }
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
  Fix f(q_with(0.0));
  f.sup.start();
  f.run_rt();
  ASSERT_TRUE(f.wait_checked(true, 500ms));
  // An impedance stream, and the joint pushed out underneath it (RT stopped, so no
  // race on the sim; each run() starts with no mode). Closing it leaves the idle
  // hold in impedance and checks the limits.
  StreamOpenRequest r;
  r.control_mode = ControlModeKind::kImpedance;
  r.timeout_s = 5.0;
  ASSERT_TRUE(f.sup.on_stream_open(r).accepted);
  f.stop_rt();
  f.sim.set_joint_positions(q_with(-2.86));
  f.exec.request_mode(&f.imp);
  f.run_rt();
  f.sup.on_stream_close({});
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

// The state lags a return to idle by a few ms, and is not re-checked at all while a
// goal runs. The refusals read measured q directly, so nothing starts with a joint
// out. Here a goal is in flight (so the state stays kWithin) and the joint is moved
// out underneath it; the sim does not track, so it stays there.
TEST(JointLimitsSupervisor, RefusedOnMeasuredQWhileTheStateLags) {
  Fix f(q_with(0.0));
  f.sim.set_position_tracking(false);
  f.sup.start();
  f.run_rt();
  ASSERT_TRUE(f.wait_checked(true, 500ms));
  TrajectoryGoal g = position_goal(f.q());
  g.trajectory.points.back().t_s = 5.0;
  ASSERT_EQ(f.sup.on_trajectory_goal(g), GoalResponse::kAccept);
  f.sup.on_trajectory_accepted(GoalId{}, g);
  const auto end = std::chrono::steady_clock::now() + 1000ms;
  while (f.be.feedback_count() == 0 && std::chrono::steady_clock::now() < end)
    std::this_thread::sleep_for(1ms);
  ASSERT_GT(f.be.feedback_count(), 0u) << "the goal is running";
  EXPECT_EQ(f.sup.on_trajectory_goal(g), GoalResponse::kAccept) << "a second goal would be taken";
  f.stop_rt();
  f.sim.set_joint_positions(q_with(-2.86));
  f.exec.request_mode(&f.pos);
  f.run_rt();
  while (f.q()[kJ] > -2.85) std::this_thread::sleep_for(1ms);
  EXPECT_EQ(f.sup.on_trajectory_goal(g), GoalResponse::kReject);
  EXPECT_EQ(f.sup.joint_limits_status().state, JointLimitsState::kWithin) << "refused on the read";
}

// --- Nothing is admitted until this run's feedback has been checked (#125 review).
// These run no RT loop: feed() is the arm's feedback, one frame at a time. ---

TEST(JointLimitsSupervisor, NothingAdmittedBeforeTheFirstFeedbackOfTheRun) {
  Fix f(q_with(0.0));
  StreamOpenRequest r;
  r.timeout_s = 0.5;
  // Not started, and started with no feedback yet: the default kWithin is not a
  // measurement, and the snapshot is all zeros.
  for (int started = 0; started < 2; ++started) {
    if (started) f.sup.start();
    std::this_thread::sleep_for(20ms);
    const JointLimitsStatus st = f.sup.joint_limits_status();
    EXPECT_FALSE(st.checked);
    EXPECT_EQ(f.sup.on_trajectory_goal(position_goal(q_with(0.0))), GoalResponse::kReject);
    const StreamOpenResult so = f.sup.on_stream_open(r);
    EXPECT_FALSE(so.accepted);
    EXPECT_EQ(so.error_code, result_code::kStreamRejected);
    EXPECT_EQ(so.message, kNoFeedbackRefusal);
    const RecoverResult rr = f.sup.recover_joint_limits();
    EXPECT_FALSE(rr.accepted);
    EXPECT_EQ(rr.message, kNoFeedbackRefusal);
  }
  f.feed();
  ASSERT_TRUE(f.wait_checked(true, 500ms));
  EXPECT_EQ(f.sup.joint_limits_status().state, JointLimitsState::kWithin);
  EXPECT_EQ(f.sup.on_trajectory_goal(position_goal(q_with(0.0))), GoalResponse::kAccept);
  EXPECT_TRUE(f.sup.on_stream_open(r).accepted);
}

// The snapshot a reconnect finds is from before the outage. The arm was moved out of
// its limits while the link was down: nothing may be admitted on the old posture.
TEST(JointLimitsSupervisor, ReconnectAdmitsNothingUntilTheNewRunsFeedback) {
  Fix f(q_with(0.0));
  f.sup.start();
  f.feed();
  ASSERT_TRUE(f.wait_checked(true, 500ms));
  ASSERT_EQ(f.sup.on_trajectory_goal(position_goal(q_with(0.0))), GoalResponse::kAccept);

  f.sup.on_link_state(LinkState::kConnecting);
  EXPECT_FALSE(f.sup.joint_limits_status().checked) << "nothing is checked while the link is down";
  f.sim.set_joint_positions(q_with(-2.86));
  f.sup.on_link_state(LinkState::kRunning);
  std::this_thread::sleep_for(20ms);  // the sampler has had every chance to check
  const JointLimitsStatus st = f.sup.joint_limits_status();
  EXPECT_FALSE(st.checked);
  EXPECT_EQ(st.state, JointLimitsState::kWithin) << "still the run before's";
  EXPECT_EQ(f.sup.on_trajectory_goal(position_goal(q_with(0.0))), GoalResponse::kReject);
  StreamOpenRequest r;
  r.timeout_s = 0.5;
  StreamOpenResult so = f.sup.on_stream_open(r);
  EXPECT_FALSE(so.accepted);
  EXPECT_EQ(so.message, kNoFeedbackRefusal);
  EXPECT_EQ(f.sup.recover_joint_limits().message, kNoFeedbackRefusal);

  f.feed();
  ASSERT_TRUE(f.wait_checked(true, 500ms));
  EXPECT_EQ(f.sup.joint_limits_status().state, JointLimitsState::kOutOfLimits);
  so = f.sup.on_stream_open(r);
  EXPECT_FALSE(so.accepted);
  EXPECT_EQ(so.message, "joint 4 is 0.200 rad past its lower limit; call /recover_joint_limits");
}

// The second layer under on_trajectory_goal: a goal that reaches the sampler before
// the run is checked (a backend that skips the goal callback) is settled, never run.
TEST(JointLimitsSupervisor, AGoalHandedOverBeforeTheRunIsCheckedIsSettledInvalid) {
  Fix f(q_with(0.0));
  f.sup.start();
  const TrajectoryGoal g = position_goal(q_with(0.0));
  f.sup.on_trajectory_accepted(GoalId{}, g);  // a backend that skipped on_trajectory_goal
  const auto end = std::chrono::steady_clock::now() + 1000ms;
  while (f.be.result_count() == 0 && std::chrono::steady_clock::now() < end)
    std::this_thread::sleep_for(1ms);
  ASSERT_EQ(f.be.result_count(), 1u);
  EXPECT_EQ(f.be.last_result().error_code, result_code::kInvalidGoal);
  EXPECT_EQ(f.be.last_result().error_string, kNoFeedbackRefusal);
}

// A reconnect that lands while the sampler is in the middle of a check: that check
// read the run before's feedback and must not mark the new run checked, and the jog
// it was about to queue must not run. The e-stop probe is the sequencing point: its
// first call is the sampler's, inside the startup check.
TEST(JointLimitsSupervisor, ARunStartDuringACheckLeavesTheNewRunUnchecked) {
  Fix f(q_with(-2.76));
  std::atomic<int> calls{0};
  f.sup.set_estop_probe([&] {
    if (calls.fetch_add(1) == 0) {
      f.sup.on_link_state(LinkState::kConnecting);
      f.sup.on_link_state(LinkState::kRunning);
    }
    return false;
  });
  f.sup.start();
  f.feed();
  ASSERT_TRUE(f.wait_recoveries(1, 1000ms)) << "the queued jog ended without running";
  std::this_thread::sleep_for(20ms);
  EXPECT_FALSE(f.sup.joint_limits_status().checked);
  EXPECT_EQ(f.sup.on_trajectory_goal(position_goal(q_with(0.0))), GoalResponse::kReject);
  f.feed();
  ASSERT_TRUE(f.wait_checked(true, 500ms));
  std::this_thread::sleep_for(100ms);
  const JointLimitsStatus st = f.sup.joint_limits_status();
  EXPECT_EQ(st.state, JointLimitsState::kOutOfLimits);
  EXPECT_EQ(st.recoveries_done, 1u) << "no jog after a reconnect";
}

// --- An e-stop between the accept and the motion ends the recovery before it moves:
// at the drain (probe call 2) and again where the trajectory is built (call 3). Call
// 0 is the startup check's, call 1 recover_joint_limits()'s. ---

class RecoveryEstopRace : public ::testing::TestWithParam<int> {};
TEST_P(RecoveryEstopRace, EstopAfterTheAcceptEndsItWithoutMotion) {
  Fix f(q_with(-2.86));
  std::atomic<int> calls{0};
  const int engage_at = GetParam();
  f.sup.set_estop_probe([&] { return calls.fetch_add(1) >= engage_at; });
  f.sup.start();
  f.run_rt();
  ASSERT_TRUE(f.wait_state(JointLimitsState::kOutOfLimits, 500ms));
  ASSERT_EQ(calls.load(), 1);
  ASSERT_TRUE(f.sup.recover_joint_limits().accepted);
  ASSERT_TRUE(f.wait_recoveries(1, 1000ms));
  EXPECT_EQ(calls.load(), engage_at + 1) << "ended at the gate this case is about";
  EXPECT_EQ(f.sup.joint_limits_status().state, JointLimitsState::kOutOfLimits);
  EXPECT_TRUE(f.stays(-2.86, 1e-9, 300ms));
}
INSTANTIATE_TEST_SUITE_P(JointLimitsSupervisor, RecoveryEstopRace, ::testing::Values(2, 3));

// --- A recovery that did not arrive holds where the arm IS (#125 review). The
// position mode's limit clamp only lets a reference move inward, so a target back at
// measured q would be clamped to wherever the reference had got to: ahead of a
// blocked joint, which then moves the moment the obstruction goes. ---

// Blocked from the start, 0.25 rad to go: the divergence guard ends it (0.2 rad).
TEST(JointLimitsSupervisor, BlockedRecoveryHoldsWhenTheObstructionGoes) {
  Fix f(q_with(-2.86));
  f.wall.put(-2.86);
  f.sup.start();
  f.run_rt();
  ASSERT_TRUE(f.wait_state(JointLimitsState::kOutOfLimits, 500ms));
  ASSERT_TRUE(f.sup.recover_joint_limits().accepted);
  ASSERT_TRUE(f.wait_recoveries(1, 6000ms));
  EXPECT_EQ(f.sup.joint_limits_status().state, JointLimitsState::kOutOfLimits);
  std::this_thread::sleep_for(20ms);  // the hold is adopted within a cycle or two
  f.wall.remove();
  EXPECT_TRUE(f.stays(-2.86, 1e-6, 500ms)) << "moved unasked to " << f.q()[kJ];
  // Still recoverable, and from where it is.
  ASSERT_TRUE(f.sup.recover_joint_limits().accepted);
  EXPECT_TRUE(f.wait_state(JointLimitsState::kWithin, 6000ms));
  EXPECT_NEAR(f.q()[kJ], f.lo[kJ] + kRecoveryMargin, 1e-3);
}

// Blocked from the start, 0.15 rad to go: inside the divergence guard, so the
// trajectory runs out its time with the joint still out.
TEST(JointLimitsSupervisor, RecoveryThatTimesOutBlockedHoldsWhenTheObstructionGoes) {
  Fix f(q_with(-2.76));
  f.estop = true;  // keeps the startup jog out of this test
  f.wall.put(-2.76);
  f.sup.start();
  f.run_rt();
  ASSERT_TRUE(f.wait_state(JointLimitsState::kOutOfLimits, 500ms));
  f.estop = false;
  ASSERT_TRUE(f.sup.recover_joint_limits().accepted);
  ASSERT_TRUE(f.wait_recoveries(1, 6000ms));
  EXPECT_EQ(f.sup.joint_limits_status().state, JointLimitsState::kOutOfLimits);
  std::this_thread::sleep_for(20ms);
  f.wall.remove();
  EXPECT_TRUE(f.stays(-2.76, 1e-6, 500ms)) << "moved unasked to " << f.q()[kJ];
}

// Blocked just inside the limit: back within, but 0.03 rad short of where it was sent.
TEST(JointLimitsSupervisor, RecoveryBlockedInsideTheLimitHoldsWhenTheObstructionGoes) {
  Fix f(q_with(-2.86));
  f.sup.start();
  f.run_rt();
  ASSERT_TRUE(f.wait_state(JointLimitsState::kOutOfLimits, 500ms));
  const double wall = f.lo[kJ] + 0.02;
  f.wall.put(wall);
  ASSERT_TRUE(f.sup.recover_joint_limits().accepted);
  ASSERT_TRUE(f.wait_recoveries(1, 6000ms));
  EXPECT_EQ(f.sup.joint_limits_status().state, JointLimitsState::kWithin);
  std::this_thread::sleep_for(20ms);
  ASSERT_NEAR(f.q()[kJ], wall, 1e-6);
  f.wall.remove();
  EXPECT_TRUE(f.stays(wall, 1e-6, 500ms)) << "moved unasked to " << f.q()[kJ];
}

// A halt ends a recovery too, and holds the same way.
TEST(JointLimitsSupervisor, HaltedBlockedRecoveryHoldsWhenTheObstructionGoes) {
  Fix f(q_with(-2.86));
  f.wall.put(-2.86);
  f.sup.start();
  f.run_rt();
  ASSERT_TRUE(f.wait_state(JointLimitsState::kOutOfLimits, 500ms));
  ASSERT_TRUE(f.sup.recover_joint_limits().accepted);
  std::this_thread::sleep_for(1500ms);  // the reference is ~0.1 rad ahead of the joint
  f.sup.on_halt(HaltReason::kOperatorRequest);
  ASSERT_TRUE(f.wait_recoveries(1, 300ms));
  std::this_thread::sleep_for(20ms);
  f.wall.remove();
  EXPECT_TRUE(f.stays(-2.86, 1e-6, 500ms)) << "moved unasked to " << f.q()[kJ];
}

// --- The startup jog's 0.15 rad cap holds for the measurement the motion is built
// from, not only for the one the check read (#125 review). ---

// The e-stop probe is the sequencing point: its first call is the sampler's, in the
// startup check, after it has read 0.10 rad out and before it queues the jog. The
// arm is moved to 0.20 rad out while the sampler waits there.
TEST(JointLimitsSupervisor, StartupJogCapIsRecheckedOnTheMeasurementItMovesFrom) {
  Fix f(q_with(-2.76));
  std::atomic<int> calls{0};
  std::atomic<bool> held{false}, release{false};
  f.sup.set_estop_probe([&] {
    if (calls.fetch_add(1) == 0) {
      held = true;
      while (!release) std::this_thread::sleep_for(100us);
    }
    return false;
  });
  f.sup.start();
  f.run_rt();
  const auto end = std::chrono::steady_clock::now() + 2000ms;
  while (!held && std::chrono::steady_clock::now() < end) std::this_thread::sleep_for(1ms);
  ASSERT_TRUE(held);
  f.stop_rt();
  f.sim.set_joint_positions(q_with(-2.86));
  f.exec.request_mode(&f.pos);  // each run() starts with no mode
  f.run_rt();
  while (f.q()[kJ] > -2.85) std::this_thread::sleep_for(1ms);
  release = true;
  ASSERT_TRUE(f.wait_recoveries(1, 2000ms));
  EXPECT_EQ(f.sup.joint_limits_status().state, JointLimitsState::kOutOfLimits);
  EXPECT_TRUE(f.stays(-2.86, 1e-9, 500ms)) << "0.20 rad is the button's, not the jog's";
}

// A frame whose q is not finite is not a measurement: the sampler's check does not
// count it, so the run stays unchecked until a real one arrives.
TEST(JointLimitsSupervisor, ANonFiniteFrameDoesNotCheckTheRun) {
  Fix f(q_with(0.0));
  f.sup.start();
  JointFeedback bad = feedback(q_with(0.0));
  bad.q[kJ] = std::numeric_limits<double>::quiet_NaN();
  f.snap.store(bad);
  std::this_thread::sleep_for(20ms);
  EXPECT_FALSE(f.sup.joint_limits_status().checked);
  EXPECT_EQ(f.sup.on_trajectory_goal(position_goal(q_with(0.0))), GoalResponse::kReject);
  f.feed();
  ASSERT_TRUE(f.wait_checked(true, 500ms));
  EXPECT_EQ(f.sup.joint_limits_status().state, JointLimitsState::kWithin);
}

// recover_joint_limits() passes its own checks, and then the link drops and comes
// back before the recovery is queued; the sampler has already taken the drop's halt
// by the time it drains it. Nothing marks that recovery as halted, so the gates are
// all that stop it being built from the snapshot the reconnect found. The probe's
// second call is recover_joint_limits()'s, after its ready and checked tests.
TEST(JointLimitsSupervisor, RecoveryAcceptedAcrossAReconnectDoesNotRunOnTheOldSnapshot) {
  Fix f(q_with(-2.86));
  std::atomic<int> calls{0};
  f.sup.set_estop_probe([&] {
    if (calls.fetch_add(1) == 1) {
      f.sup.on_link_state(LinkState::kConnecting);
      f.sup.on_link_state(LinkState::kRunning);
      std::this_thread::sleep_for(20ms);  // the sampler takes the halt
    }
    return false;
  });
  f.sup.start();
  f.feed();
  ASSERT_TRUE(f.wait_state(JointLimitsState::kOutOfLimits, 500ms));
  ASSERT_EQ(calls.load(), 1);
  ASSERT_TRUE(f.sup.recover_joint_limits().accepted);
  // 0.25 rad at 0.1 rad/s would take seconds: ended at once means never started.
  EXPECT_TRUE(f.wait_recoveries(1, 500ms)) << "running on the snapshot from before the reconnect";
  const JointLimitsStatus st = f.sup.joint_limits_status();
  EXPECT_EQ(st.state, JointLimitsState::kOutOfLimits);
  EXPECT_FALSE(st.checked);
}

// --- The same gate through a real ArmLink: comms lost, the arm moved out of its
// limits during the outage, a clear, and a first exchange that takes 40 ms. Until
// that exchange returns, the link is up and the only snapshot is the one from
// before the loss. ---

namespace {
// Between the link and the sim. Everything here runs on the link's thread, the only
// one that uses the transport; the test steers it through the atomics.
struct Outage : Transport {
  explicit Outage(SimTransport& s) : sim(s) {}
  void connect() override {
    sim.connect();
    if (moved.exchange(false)) sim.set_joint_positions(q_after);
  }
  void set_servoing_low_level() override {
    sim.set_servoing_low_level();
    first_exchange = true;
  }
  void set_actuator_modes(const ActuatorModes& m, const JointCommand* hold) override {
    sim.set_actuator_modes(m, hold);
  }
  void exchange(const JointCommand& c, JointFeedback& fb) override {
    if (drop.load()) throw TransportTimeout("test: lost");
    if (first_exchange) {
      first_exchange = false;
      std::this_thread::sleep_for(std::chrono::milliseconds(slow_first_ms.load()));
    }
    sim.exchange(c, fb);
  }
  void send(const JointCommand& c) override { sim.send(c); }
  void receive(JointFeedback& fb) override { sim.receive(fb); }
  void safe_shutdown() override { sim.safe_shutdown(); }
  void release_low_level() override { sim.release_low_level(); }
  bool arm_in_fault() override { return sim.arm_in_fault(); }
  void clear_faults() override { sim.clear_faults(); }
  SimTransport& sim;
  std::atomic<bool> drop{false};  // exchanges time out
  JointVec q_after = JointVec::Zero();
  std::atomic<bool> moved{false};     // the next connect finds the arm at q_after
  std::atomic<int> slow_first_ms{0};  // the first exchange after entering low-level
  bool first_exchange = false;        // link thread only
};

ExecutorConfig link_exec() {
  ExecutorConfig c{1000.0, Pacing::kSleepSpin, {}};
  c.exit_on_fault = true;  // ArmLink requires it
  return c;
}
ArmLinkConfig fast_link() {
  ArmLinkConfig c;
  c.retry_period_s = 0.01;
  c.fault_poll_hz = 1000.0;
  c.health_period_s = 0.005;
  c.clear_settle_s = 0.05;
  return c;
}

// SimTransport -> Outage -> FeedbackTap -> RtExecutor, run by an ArmLink that tells
// the Supervisor. The link itself talks to Outage, so its polls while faulted do not
// refresh the snapshot: the reconnect finds the one from before the loss.
struct LinkRig {
  Dynamics dyn{URDF_PATH}, pump_dyn{URDF_PATH};
  JointFeedback init;
  SimTransport sim;
  Outage out{sim};
  Seqlock<JointFeedback> snap;
  FeedbackTap tap{out, snap};
  SampleRing ring{1u << 12};
  JointPositionMode pos{dyn};
  JointImpedanceMode imp{dyn};
  JointTorqueMode tau{dyn};
  JointVelocityMode vel{dyn};
  RtExecutor exec{tap, ring, link_exec()};
  FakeBackend be;
  SupervisorDeps deps{&pos, &imp, &tau, &vel, &exec, &snap, &pump_dyn, &be, &be};
  Supervisor sup{deps};
  ArmLink link{out, exec, &sup, fast_link()};
  std::atomic<bool> stop{false};
  std::thread th;

  explicit LinkRig(const JointVec& q0) : init(feedback(q0)), sim(init) {}
  ~LinkRig() {
    stop = true;
    if (th.joinable()) th.join();
    sup.stop();
  }
  void run() {
    th = std::thread([this] { link.run(stop); });
  }
  bool wait_link(LinkState s, std::chrono::milliseconds timeout = 5000ms) {
    const auto end = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < end) {
      if (link.status().state == s) return true;
      std::this_thread::sleep_for(1ms);
    }
    return false;
  }
  bool wait_checked(std::chrono::milliseconds timeout = 2000ms) {
    const auto end = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < end) {
      if (sup.joint_limits_status().checked) return true;
      std::this_thread::sleep_for(1ms);
    }
    return false;
  }
};
}  // namespace

TEST(JointLimitsSupervisor, ThroughArmLinkNothingIsAdmittedOnThePreOutageSnapshot) {
  LinkRig r(q_with(0.0));
  r.sup.start();
  r.run();
  ASSERT_TRUE(r.wait_link(LinkState::kRunning));
  ASSERT_TRUE(r.wait_checked());
  const TrajectoryGoal g = position_goal(q_with(0.0));
  ASSERT_EQ(r.sup.on_trajectory_goal(g), GoalResponse::kAccept);

  r.out.q_after = q_with(-2.86);
  r.out.moved = true;
  r.out.drop = true;
  ASSERT_TRUE(r.wait_link(LinkState::kConnecting));
  r.out.drop = false;
  ASSERT_TRUE(r.wait_link(LinkState::kFaulted));  // a loss while commanding waits for a clear
  EXPECT_FALSE(r.sup.joint_limits_status().checked);
  JointFeedback before;
  ASSERT_TRUE(r.snap.load(before));
  ASSERT_NEAR(before.q[kJ], 0.0, 1e-9) << "the snapshot is still the pre-outage posture";

  // Ask for work as fast as possible from the clear until the new run is checked.
  r.out.slow_first_ms = 40;
  std::atomic<bool> done{false};
  long window = 0, goals = 0, streams = 0;
  std::thread hammer([&] {
    StreamOpenRequest so;
    so.timeout_s = 0.5;
    while (!done.load()) {
      const bool in_window = r.sup.arm_ready() && !r.sup.joint_limits_status().checked;
      if (r.sup.on_trajectory_goal(g) == GoalResponse::kAccept) ++goals;
      if (r.sup.on_stream_open(so).accepted) {
        ++streams;
        r.sup.on_stream_close({});
      }
      if (in_window) ++window;
    }
  });
  ASSERT_TRUE(r.link.request_clear());
  const bool running = r.wait_link(LinkState::kRunning);
  const bool checked = r.wait_checked();
  std::this_thread::sleep_for(50ms);
  done = true;
  hammer.join();
  ASSERT_TRUE(running);
  ASSERT_TRUE(checked);
  EXPECT_GT(window, 0) << "never saw the link up with the run unchecked: the test proves nothing";
  EXPECT_EQ(goals, 0) << "accepted on the pre-outage snapshot";
  EXPECT_EQ(streams, 0) << "opened on the pre-outage snapshot";
  const JointLimitsStatus st = r.sup.joint_limits_status();
  EXPECT_EQ(st.state, JointLimitsState::kOutOfLimits);
  EXPECT_EQ(st.recoveries_done, 0u) << "no jog after a fault";
  JointFeedback after;
  ASSERT_TRUE(r.snap.load(after));
  EXPECT_NEAR(after.q[kJ], -2.86, 1e-9);
}

// --- recover_joint_limits() says "every joint is within its limits" only of a run
// whose feedback has been checked. With the link down, or up and not yet checked,
// the state is the run before's (or the default) and says nothing about the arm now.
// No RT loop: feed() is the arm's feedback. ---

TEST(JointLimitsSupervisor, RecoverRefusalNeverVouchesForAnUncheckedRun) {
  const std::string within = "nothing to recover: every joint is within its limits";
  Fix f(q_with(0.0));
  // The default state is kWithin. Not started, then started with no feedback.
  EXPECT_EQ(f.sup.recover_joint_limits().message, kNoFeedbackRefusal);
  f.sup.start();
  std::this_thread::sleep_for(20ms);
  ASSERT_EQ(f.sup.joint_limits_status().state, JointLimitsState::kWithin);
  EXPECT_EQ(f.sup.recover_joint_limits().message, kNoFeedbackRefusal);

  // Checked and healthy: now it is a measurement.
  f.feed();
  ASSERT_TRUE(f.wait_checked(true, 500ms));
  EXPECT_EQ(f.sup.recover_joint_limits().message, within);

  // Link down: the state is still kWithin, and it is the last run's.
  f.sup.on_link_state(LinkState::kConnecting);
  ASSERT_EQ(f.sup.joint_limits_status().state, JointLimitsState::kWithin);
  EXPECT_EQ(f.sup.recover_joint_limits().message, "arm not ready");
  f.sup.on_link_state(LinkState::kFaulted);
  EXPECT_EQ(f.sup.recover_joint_limits().message, "arm not ready");

  // Back up, the arm moved out during the outage, no feedback yet.
  f.sim.set_joint_positions(q_with(-2.86));
  f.sup.on_link_state(LinkState::kRunning);
  std::this_thread::sleep_for(20ms);
  ASSERT_EQ(f.sup.joint_limits_status().state, JointLimitsState::kWithin);
  RecoverResult rr = f.sup.recover_joint_limits();
  EXPECT_FALSE(rr.accepted);
  EXPECT_EQ(rr.message, kNoFeedbackRefusal);

  // Checked and recoverable.
  f.feed();
  ASSERT_TRUE(f.wait_checked(true, 500ms));
  ASSERT_EQ(f.sup.joint_limits_status().state, JointLimitsState::kOutOfLimits);
  rr = f.sup.recover_joint_limits();
  EXPECT_TRUE(rr.accepted) << rr.message;
  EXPECT_EQ(rr.message, "moving joint 4 back inside its limits");
  EXPECT_EQ(f.sup.recover_joint_limits().message, "a recovery is already running");
}

// Never checked and the link down: the link is the answer, not the feedback.
TEST(JointLimitsSupervisor, RecoverRefusalNamesTheLinkBeforeTheFeedback) {
  Fix f(q_with(0.0));
  f.sup.start();
  f.sup.on_link_state(LinkState::kConnecting);
  EXPECT_EQ(f.sup.recover_joint_limits().message, "arm not ready");
}

// The state changes between recover_joint_limits()'s first look and its queueing
// (here: a second caller gets in, from the e-stop probe, which runs in that gap).
// The refusal is the one for the state it lost to, not "within its limits": the
// joint is 0.20 rad out the whole time.
TEST(JointLimitsSupervisor, RecoverRefusalAfterLosingARaceIsStillTrue) {
  Fix f(q_with(-2.86));
  std::atomic<int> calls{0};
  RecoverResult inner;
  f.sup.set_estop_probe([&] {
    if (calls.fetch_add(1) == 1) inner = f.sup.recover_joint_limits();
    return false;
  });
  f.sup.start();
  f.feed();
  ASSERT_TRUE(f.wait_state(JointLimitsState::kOutOfLimits, 500ms));
  ASSERT_EQ(calls.load(), 1);  // the startup check's
  const RecoverResult outer = f.sup.recover_joint_limits();
  EXPECT_TRUE(inner.accepted) << inner.message;
  EXPECT_FALSE(outer.accepted);
  EXPECT_EQ(outer.message, "a recovery is already running");
}
