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
#include <vector>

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

using Clock = std::chrono::steady_clock;

// One exchange as the arm saw it: where it was, and when on the steady clock. The
// time is taken on entry, so everything the position reflects happened before it.
struct Sample {
  Clock::time_point t;
  JointVec q;
};

// An obstruction on joint 4, between the driver and the sim's ideal position servo:
// while `at` is set, a position command further inward (+) than it stops there, so
// the joint stays put however far the reference runs ahead, and goes wherever the
// command says the cycle the wall is taken away. Atomic: flipped while the loop runs.
// It also keeps the trace of every exchange (the first 16 s at 1 kHz), which is the
// only place a test can put a clock on a sample without touching the driver.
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
    const Clock::time_point t = Clock::now();
    inner.exchange(blocked(c), fb);
    const size_t n = traced.load(std::memory_order_relaxed);
    if (n == trace.size()) return;
    trace[n] = {t, fb.q};
    traced.store(n + 1, std::memory_order_release);
  }
  // The exchanges so far. Entries below `traced` are never written again.
  std::vector<Sample> samples() const {
    return {trace.begin(), trace.begin() + long(traced.load(std::memory_order_acquire))};
  }
  void send(const JointCommand& c) override { inner.send(blocked(c)); }
  void receive(JointFeedback& fb) override { inner.receive(fb); }
  void safe_shutdown() override { inner.safe_shutdown(); }
  void release_low_level() override { inner.release_low_level(); }
  bool arm_in_fault() override { return inner.arm_in_fault(); }
  void clear_faults() override { inner.clear_faults(); }
  Transport& inner;
  std::atomic<double> at{std::numeric_limits<double>::quiet_NaN()};
  std::vector<Sample> trace = std::vector<Sample>(1u << 14);
  std::atomic<size_t> traced{0};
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

// The sampler publishes a limits state and only then calls the e-stop probe, so a
// test that has seen the state has not yet seen that call. Waits for the n-th.
bool wait_calls(const std::atomic<int>& calls, int n, std::chrono::milliseconds timeout) {
  const auto end = Clock::now() + timeout;
  while (calls.load() < n && Clock::now() < end) std::this_thread::sleep_for(100us);
  return calls.load() >= n;
}

// --- The recovery envelope, checked on the trace of a run. ---
//
// The plan for joint 4 from q0 to `target` is a cubic with zero end velocities that
// lasts T = 1.5 d / kRecoverySpeed, which is what makes its peak speed kRecoverySpeed
// (JointLimits.RecoveryTrajectorySpeedBound pins that on the plan itself, with no
// clock in it). Here it is written out again, from the constant alone, as what the
// arm is held against.
//
// The driver follows that plan on wall time: the trajectory clock starts no earlier
// than the recovery was asked for and never runs faster than the wall clock, and the
// arm only ever moves to where the plan has already been. A late thread makes the
// arm late. Nothing makes it early. So:
//
//   ahead of the plan   never, by any amount (1e-9 rad is arithmetic). This is the
//                       speed bound and the duration bound in one: at wall time t
//                       after being asked the arm has gone no further than the plan
//                       has by t, and it cannot arrive before T.
//   behind the plan     by scheduling only, and by no more than kMaxBehind.
//
// Over any stretch of wall time the arm therefore covers at most what the plan covers
// in it plus the distance it was behind at the start of it: it is faster than
// kRecoverySpeed only while catching up (the position mode closes on a target that
// jumped at its own rate limit), and by no more than kMaxBehind in all.
//
// What this replaced divided distance by frames x 1 ms. A loop that is not on an RT
// kernel loses frames and does not make them up (rt_executor resyncs after an
// overrun), so 50 frames that took 53 ms read as 0.106 rad/s from an arm doing 0.100.
//
// kMaxBehind is the one allowance for the machine, and it is a distance, not a
// speed: how far scheduling may leave the arm behind the plan, which is also all it
// can then make up faster than the plan. Measured with this check on x86_64 under
// SCHED_OTHER, 864 runs each on 2b25702 and on this tree, which agree:
//   an idle machine                             0.3 to 0.5 mrad (the 3 to 5 ms from
//                                               the request to the first command)
//   48 or 96 copies of the test at once,
//   12 pinned to 2 cores, 16 pinned to 4,
//   or one beside 4 busy loops on 2 cores       under 1 mrad
//   24 copies pinned to 1 core                  4 mrad
// and never ahead. 20 mrad is 200 ms of plan at full speed.
constexpr double kMaxBehind = 0.02;  // rad

struct Envelope {
  bool ok = true;
  std::string why;
  double ahead = 0.0;       // furthest ahead of the plan, rad
  double behind = 0.0;      // furthest behind it
  double arrived_s = -1.0;  // from `asked` to the first sample at the target
};
double plan_duration(double q0, double target) {
  return 1.5 * std::abs(target - q0) / kRecoverySpeed;
}
double plan_at(double q0, double target, double t_s) {
  const double u = std::min(1.0, std::max(0.0, t_s / plan_duration(q0, target)));
  return q0 + (target - q0) * (3.0 * u * u - 2.0 * u * u * u);
}
// Joints other than kJ never move, kJ never moves back out, and kJ keeps to the plan
// that starts at `asked`, the last moment before the recovery could have begun.
Envelope check_envelope(const std::vector<Sample>& trace, Clock::time_point asked,
                        const JointVec& q0, double target) {
  Envelope e;
  const auto fail = [&e](const std::string& why) {
    if (e.ok) e.why = why;
    e.ok = false;
  };
  const double inward = target > q0[kJ] ? 1.0 : -1.0;
  double prev = q0[kJ], ahead_at = 0.0, behind_at = 0.0;
  for (const Sample& s : trace) {
    if (s.t < asked) continue;
    const double t = std::chrono::duration<double>(s.t - asked).count();
    for (int i = 0; i < kNumJoints; ++i)
      if (i != kJ && std::abs(s.q[i] - q0[i]) > 1e-9)
        fail("joint index " + std::to_string(i) + " moved");
    if ((s.q[kJ] - prev) * inward < -1e-9) fail("joint 4 moved outward");
    prev = s.q[kJ];
    const double behind = (plan_at(q0[kJ], target, t) - s.q[kJ]) * inward;
    if (behind > e.behind) e.behind = behind, behind_at = t;
    if (-behind > e.ahead) e.ahead = -behind, ahead_at = t;
    if (e.arrived_s < 0.0 && std::abs(s.q[kJ] - target) <= 1e-9) e.arrived_s = t;
  }
  if (e.ahead > 1e-9)
    fail("joint 4 ahead of the plan, by " + std::to_string(e.ahead * 1e3) + " mrad " +
         std::to_string(ahead_at) + " s in: too fast");
  if (e.behind > kMaxBehind)
    fail("joint 4 behind the plan, by " + std::to_string(e.behind * 1e3) + " mrad " +
         std::to_string(behind_at) + " s in");
  return e;
}
// Waits for `done` or the timeout, and for the arm to be at the target, then checks
// the run so far.
Envelope watch(Fix& f, Clock::time_point asked, const JointVec& q0, double target,
               std::function<bool()> done, std::chrono::milliseconds timeout) {
  const auto end = Clock::now() + timeout;
  while (Clock::now() < end && !done()) std::this_thread::sleep_for(1ms);
  // `done` is the sampler's. The arm takes the last target a cycle or two later, and
  // the trace has that exchange before the snapshot shows it.
  const auto settled = Clock::now() + 500ms;
  while (Clock::now() < settled && std::abs(f.q()[kJ] - target) > 1e-9)
    std::this_thread::sleep_for(1ms);
  return check_envelope(f.wall.samples(), asked, q0, target);
}

// A run as check_envelope sees one: joint 4 at the plan's position for trajectory
// time `at(t)`, sampled every `every_s` of wall time for 5 s from `asked`.
std::vector<Sample> run_of(Clock::time_point asked, double q0, double target, double every_s,
                           const std::function<double(double)>& at) {
  std::vector<Sample> out;
  for (double t = 0.0; t < 5.0; t += every_s) {
    const auto when =
        asked + std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(t));
    out.push_back({when, q_with(plan_at(q0, target, at(t)))});
  }
  return out;
}
}  // namespace

// --- The envelope check on runs made up for it: what it must pass, and what it must
// not. 0.25 rad, so the plan takes 3.75 s. ---

TEST(RecoveryEnvelope, PassesARunThatIsLateAndLosesFrames) {
  const Clock::time_point asked = Clock::now();
  const double q0 = -2.86, target = -2.61;
  // 3 ms from the request to the first command, one exchange every 1.2 ms (a loop
  // losing one frame in six, which read as 0.12 rad/s by the frame count), and
  // nothing new for 30 ms, one second in, made up at once.
  const Envelope e = check_envelope(run_of(asked, q0, target, 0.0012,
                                           [](double t) {
                                             if (t >= 1.0 && t < 1.03) return 0.997;
                                             return t - 0.003;
                                           }),
                                    asked, q_with(q0), target);
  EXPECT_TRUE(e.ok) << e.why;
  EXPECT_NEAR(e.behind, 0.0027, 2e-4) << "33 ms of plan near 0.08 rad/s";
  EXPECT_GE(e.arrived_s, 3.75);
}

TEST(RecoveryEnvelope, FailsARunThatIsTooFast) {
  const Clock::time_point asked = Clock::now();
  const double q0 = -2.86, target = -2.61;
  // The whole move 2 % fast (a peak of 0.102 rad/s), on a perfect 1 kHz loop and
  // starting 3 ms late. The bound this replaced allowed 5 %.
  Envelope e =
      check_envelope(run_of(asked, q0, target, 0.001, [](double t) { return 1.02 * (t - 0.003); }),
                     asked, q_with(q0), target);
  EXPECT_FALSE(e.ok);
  EXPECT_NE(e.why.find("ahead of the plan"), std::string::npos) << e.why;
  EXPECT_LT(e.arrived_s, 3.75 - 1e-3);
  // 3 ms late, as it should be, until two seconds in it makes up 4 ms at once: from
  // there a millisecond of plan (0.1 mrad) ahead.
  e = check_envelope(
      run_of(asked, q0, target, 0.001, [](double t) { return t < 2.0 ? t - 0.003 : t + 0.001; }),
      asked, q_with(q0), target);
  EXPECT_FALSE(e.ok);
  EXPECT_NE(e.why.find("ahead of the plan"), std::string::npos) << e.why;
  EXPECT_NEAR(e.ahead, 1e-4, 1e-5);
}

TEST(RecoveryEnvelope, FailsARunThatFallsFarBehindOrMovesAnythingElse) {
  const Clock::time_point asked = Clock::now();
  const double q0 = -2.86, target = -2.61;
  // Nothing new for 400 ms at full speed: 40 mrad to make up.
  Envelope e = check_envelope(run_of(asked, q0, target, 0.001,
                                     [](double t) {
                                       if (t >= 1.8 && t < 2.2) return 1.8;
                                       return t;
                                     }),
                              asked, q_with(q0), target);
  EXPECT_FALSE(e.ok);
  EXPECT_NE(e.why.find("behind the plan"), std::string::npos) << e.why;

  std::vector<Sample> run = run_of(asked, q0, target, 0.001, [](double t) { return t; });
  run[2000].q[kJ] = run[1999].q[kJ] - 1e-6;
  EXPECT_EQ(check_envelope(run, asked, q_with(q0), target).why, "joint 4 moved outward");
  run = run_of(asked, q0, target, 0.001, [](double t) { return t; });
  run[2000].q[0] += 1e-6;
  EXPECT_EQ(check_envelope(run, asked, q_with(q0), target).why, "joint index 0 moved");
}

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
  const double target = f.lo[kJ] + kRecoveryMargin;
  const Clock::time_point asked = Clock::now();
  const RecoverResult rr = f.sup.recover_joint_limits();
  ASSERT_TRUE(rr.accepted) << rr.message;
  EXPECT_EQ(rr.message, "moving joint 4 back inside its limits");
  EXPECT_EQ(f.sup.joint_limits_status().state, JointLimitsState::kRecovering);
  // A goal is refused while the recovery runs.
  EXPECT_EQ(f.sup.on_trajectory_goal(position_goal(q0)), GoalResponse::kReject);
  const Envelope e = watch(
      f, asked, q0, target,
      [&] { return f.sup.joint_limits_status().state != JointLimitsState::kRecovering; }, 6000ms);
  EXPECT_TRUE(e.ok) << e.why;
  // 0.25 rad at a peak of 0.1 rad/s takes 3.75 s, and the arm no less.
  const double T = plan_duration(q0[kJ], target);
  EXPECT_NEAR(T, 3.75, 1e-3);
  EXPECT_GE(e.arrived_s, T - 1e-3);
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
  const JointVec q0 = q_with(-2.76);
  Fix f(q0);
  const double target = f.lo[kJ] + kRecoveryMargin;
  f.sup.start();
  const Clock::time_point asked = Clock::now();  // no feedback, so no jog, before the loop
  f.run_rt();
  const Envelope e = watch(
      f, asked, q0, target, [&] { return f.sup.joint_limits_status().recoveries_done == 1; },
      4000ms);
  EXPECT_TRUE(e.ok) << e.why;
  // 0.15 rad at a peak of 0.1 rad/s takes 2.25 s.
  const double T = plan_duration(q0[kJ], target);
  EXPECT_NEAR(T, 2.25, 1e-3);
  EXPECT_GE(e.arrived_s, T - 1e-3);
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
  ASSERT_TRUE(wait_calls(calls, 1, 500ms)) << "the startup check's";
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
  ASSERT_TRUE(wait_calls(calls, 1, 500ms)) << "the startup check's";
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
  ASSERT_TRUE(wait_calls(calls, 1, 500ms)) << "the startup check's";
  ASSERT_EQ(calls.load(), 1);
  const RecoverResult outer = f.sup.recover_joint_limits();
  EXPECT_TRUE(inner.accepted) << inner.message;
  EXPECT_FALSE(outer.accepted);
  EXPECT_EQ(outer.message, "a recovery is already running");
}
