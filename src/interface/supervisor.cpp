#include "kinova_lowlevel/interface/supervisor.h"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <string>

#include "kinova_lowlevel/cartesian.h"  // ee_wrench_from_residual
#include "kinova_lowlevel/rt_system.h"  // raise_thread
namespace kinova::interface {
using clock = std::chrono::steady_clock;
static double secs_since(clock::time_point t0) {
  return std::chrono::duration<double>(clock::now() - t0).count();
}

static const char* halt_reason_string(HaltReason r) {
  switch (r) {
    case HaltReason::kOwnershipRevoked:
      return "halted: ownership revoked";
    case HaltReason::kEmergencyStop:
      return "halted: emergency stop";
    case HaltReason::kOperatorRequest:
      return "halted: operator request";
    case HaltReason::kArmUnavailable:
      return "halted: arm fault or connection lost";
    case HaltReason::kContact:
      return "halted: unexpected contact";
  }
  return "halted";
}
// A contact stop has its own code: its recovery is a clear, not a retry.
static int halt_result_code(HaltReason r) {
  return r == HaltReason::kContact ? result_code::kContactStop : result_code::kHalted;
}
static const char* const kContactRefusal = "stopped on unexpected contact; call /clear_faults";

namespace {
// Named so the throw says which field, not merely that something was null.
template <typename T>
T& require(T* p, const char* field) {
  if (!p)
    throw std::invalid_argument(std::string("SupervisorDeps::") + field +
                                " is required and was null");
  return *p;
}
}  // namespace

Supervisor::Supervisor(const SupervisorDeps& d)
    : pos_(require(d.pos, "pos")),
      imp_(require(d.imp, "imp")),
      tau_(require(d.tau, "tau")),
      vel_(require(d.vel, "vel")),
      exec_(require(d.exec, "exec")),
      snap_(require(d.snap, "snap")),
      pump_dyn_(require(d.pump_dyn, "pump_dyn")),
      stream_(require(d.stream, "stream")),
      action_(require(d.action, "action")),
      grip_(d.grip),
      contact_(d.contact),
      contact_profiles_(d.contact_profiles),
      cfg_(d.cfg) {
  // Negated so NaN fails too.
  if (!(cfg_.sampler_hz > 0.0 && cfg_.sampler_hz <= kMaxSamplerHz))
    throw std::invalid_argument("SupervisorConfig::sampler_hz must be in (0, " +
                                std::to_string(kMaxSamplerHz) + "], got " +
                                std::to_string(cfg_.sampler_hz));
  if (contact_) {
    const ThresholdCheck c = validate_profiles(contact_profiles_);
    if (!c.ok) throw std::invalid_argument("SupervisorDeps::contact_profiles: " + c.message);
    if (contact_profiles_.ceiling != contact_->ceiling())
      throw std::invalid_argument(
          "SupervisorDeps::contact_profiles.ceiling must equal the ContactMonitor's ceiling");
    // The driver starts in kDefault, whatever the monitor was built with.
    contact_theta_ = contact_profiles_.normal;
    contact_->set_thresholds(contact_theta_);
  }
  // Cache which joints wrap (and the limits themselves -- the sampler's
  // compliant-velocity integrate step clamps against them), once, from the same
  // URDF source JointPositionMode reads. The executor's divergence guard needs
  // the wrap flags; see TrajectoryExecutor::tick. Dynamics is not thread-safe
  // against the RT loop, so this is read here in the constructor rather than
  // per mode switch.
  pump_dyn_.joint_limits(q_lower_, q_upper_);
  pump_dyn_.velocity_limits(v_max_);
  for (int i = 0; i < kinova::kNumJoints; ++i)
    continuous_[i] = !std::isfinite(q_lower_[i]) && !std::isfinite(q_upper_[i]);
  // The session default = MEDIUM GAINS over the mode's CONSTRUCTED params.
  // Seeding from profile_params alone made the first kSessionDefault
  // resolution replace the whole struct, silently resetting every
  // deployment-tuned non-gain field -- ik limits, cmd_timeout_s, ramp -- to
  // struct defaults (review finding).
  session_default_params_ =
      overlay_profile_gains(imp_.params(), profile_params(GainsProfile::kMedium));
}
Supervisor::~Supervisor() { stop(); }

void Supervisor::start() {
  exec_.request_mode(&pos_);         // initial mode = position
  traj_.emplace(pos_, continuous_);  // executor bound to the active mode's sink
  active_mode_kind_.store(ControlModeKind::kPosition);
  traj_bound_kind_ = ControlModeKind::kPosition;
  t0_ = clock::now();      // origin for every session/expiry stamp
  arm_limits_check(true);  // a run start (with no ArmLink, the only one)
  running_.store(true);
  sampler_ = std::thread([this] { sampler_loop(); });
  if (cfg_.sampler_priority > 0) {
    // Raised from here, not from inside the thread, so pump_ below is spawned
    // by a normal thread and does not inherit the policy.
    const std::string err = kinova::raise_shared_thread(
        sampler_.native_handle(), cfg_.sampler_priority, exec_.config().rt.cpu);
    if (err.empty()) {
      std::fprintf(stderr, "Supervisor: sampler thread SCHED_FIFO %d\n", cfg_.sampler_priority);
    } else {
      std::fprintf(stderr, "Supervisor: sampler thread stays a normal thread: %s\n", err.c_str());
    }
  }
  pump_ = std::thread([this] { pump_loop(); });
}
void Supervisor::stop() {
  if (!running_.exchange(false)) return;
  if (sampler_.joinable()) sampler_.join();
  if (pump_.joinable()) pump_.join();
}

void Supervisor::pump_loop() {
  const auto period = std::chrono::duration<double>(1.0 / cfg_.pump_hz);
  const auto t0 = clock::now();
  uint32_t published_version = 0;  // the snapshot version last published
  uint32_t contact_version = 0;    // the contact status version seen last iteration
  while (running_.load(std::memory_order_acquire)) {
    // Checked every iteration, published or not: the RT loop stores a status every
    // cycle, so one that has not moved since the last iteration is frozen.
    const uint32_t cv = contact_ ? contact_->status_version() : 0;
    const bool contact_live = cv != contact_version;
    contact_version = cv;
    JointFeedback fb;
    // Only feedback new since the last publish. While the link reconnects
    // nothing refreshes the snapshot, and while faulted ArmLink's polls may get
    // no answer: republishing the last state with a fresh stamp would present a
    // frozen pose as live. (Version 0: never written, the default JointFeedback.)
    const uint32_t version = snap_.version();
    if (version != published_version && snap_.load(fb)) {
      published_version = version;
      ArmState s;
      s.q = fb.q;
      s.qd = fb.qd;
      s.tau = fb.tau;
      s.fault = fb.fault;
      s.stamp_s = secs_since(t0);
      {
        // Shared with the sampler's twist resolution; see dyn_mtx_ in the header.
        std::lock_guard<PiMutex> dl(dyn_mtx_);
        s.ee_pose = pump_dyn_.fk(fb.q);
        pump_dyn_.jacobian(fb.q, pump_J_);
        // Under dyn_mtx_ like fk/jacobian: the sampler shares pump_dyn_ (and
        // its Pinocchio Data scratch), so gravity() must not race its ticks.
        pump_dyn_.gravity(fb.q, pump_g_);
      }
      s.ee_twist = pump_J_ * fb.qd;
      // The external joint torque, from the observer once it has settled: its
      // residual r, read through the status Seqlock the RT loop already publishes.
      // Only a status stored since the last iteration counts: with the RT loop
      // stopped (ArmLink faulted still delivers feedback) it is frozen, and its r
      // would be a stale push presented as live. Otherwise quasi-statics in the one normalized
      // convention (JointFeedback::tau): motor + external = gravity, so the
      // externally applied joint torque is g(q) - tau. Both are positive as the
      // environment applies it. See ArmState::ee_wrench. Under a fault the torque
      // feedback may be stale or zeroed, so publish NaN -- a runtime-checkable "no
      // measurement", not a confident garbage number beside a fault flag.
      ContactStatus cs;
      const bool observer = contact_ && contact_live && contact_->status(cs) && cs.settled;
      if (fb.fault)
        s.ee_wrench.setConstant(std::numeric_limits<double>::quiet_NaN());
      else if (observer)
        s.ee_wrench = kinova::ee_wrench_from_residual(pump_J_, cs.r);
      else
        s.ee_wrench = kinova::ee_wrench_from_residual(pump_J_, pump_g_ - fb.tau);
      s.speed_override = speed_override_.load();
      state_snap_.store(s);
      stream_.publish_state(s);
    }
    std::this_thread::sleep_for(std::chrono::duration_cast<clock::duration>(period));
  }
}

void Supervisor::sampler_loop() {  // fleshed out in Tasks 6-9
  const auto period = std::chrono::duration<double>(1.0 / cfg_.sampler_hz);
  const auto t0 = clock::now();
  GoalId active_id{};
  bool have_active = false;
  JointVec q_meas = JointVec::Zero();  // last-good measured q; reused when a snapshot read fails
  bool have_q_meas = false;            // false until the FIRST successful snapshot read:
                                       // q_meas is still the Zero initializer before that,
                                       // and nothing downstream may treat it as a posture
  auto last_tick = clock::now();       // for the compliant-velocity integration dt
  bool was_latched = false;            // the contact latch as of the last iteration
  // The global speed scale in force (#114). Starts AT the target, so a
  // deployment default set before start() is in force from the first tick
  // rather than ramped into.
  double speed = speed_override_.load();
  while (running_.load(std::memory_order_acquire)) {
    // Measured wall dt, one per iteration. The loop paces with sleep_for, so the
    // real period jitters above 1/sampler_hz under load; integrating with the
    // NOMINAL period would make the commanded velocity rate-inaccurate by exactly
    // that jitter. A stall cannot produce a reference jump: the leash bounds the
    // lead regardless of dt.
    const auto tick_now = clock::now();
    const double tick_dt = std::chrono::duration<double>(tick_now - last_tick).count();
    last_tick = tick_now;
    // ONE slewed speed scale per tick, read by every consumer: the executor
    // below, the compliant-velocity step, and (through these atomics) the
    // modes' caps at 1 kHz. Pushed every tick, not only while a stream is open,
    // so there is no state to reset on close, halt or link drop -- and the
    // trajectory and its cap shrink together, never one before the other.
    speed = slew_scale(speed, speed_override_.load(), tick_dt);
    speed_applied_.store(speed);
    pos_.set_speed_scale(speed);
    imp_.set_speed_scale(speed);
    vel_.set_speed_scale(speed);
    // 0-) the RT loop latched a contact stop (and is already floating): one
    //     kContact halt per rising edge, taken by step 0 in this same iteration.
    //     A clear resets the edge: this thread can miss the unlatched spell (a
    //     mode settle is longer than the 5/K re-settle), and a re-trip after a
    //     clear is a new edge even if every sample here read latched.
    if (contact_cleared_.exchange(false)) was_latched = false;
    const bool latched = contact_latched();
    if (latched && !was_latched) on_halt(HaltReason::kContact);
    was_latched = latched;
    // 0) a halt jumps the queue: settle everything ACCEPTed, then hold where the arm IS.
    bool halt = false;
    HaltReason hr = HaltReason::kOwnershipRevoked;
    {
      std::lock_guard<PiMutex> l(q_mtx_);
      if (halt_pending_) {
        halt = true;
        hr = halt_reason_;
        halt_pending_ = false;
      }
    }
    if (halt) {
      TrajectoryResult r;
      r.error_code = halt_result_code(hr);
      r.error_string = halt_reason_string(hr);
      // A halted recovery has not arrived: see step 2 for why its hold differs.
      const bool was_recovery = have_active && active_recovery_;
      if (have_active) settle_goal(active_id, active_recovery_, r);
      // A goal this thread started while the link was dropping may have requested
      // its own mode after on_link_state lined position up. The next run must
      // still adopt position, so line it up again. Keyed on readiness, not on hr:
      // a second halt (an e-stop) arriving first overwrites the reason.
      if (!ready_.load()) {
        exec_.request_mode(&pos_);
        active_mode_kind_.store(ControlModeKind::kPosition);
      }
      // ONE load of the running mode: a backend on_stream_open landing between two
      // reads would bind traj_ to one sink and record the OTHER kind, which is the
      // silent mis-mapping traj_bound_kind_ exists to prevent.
      const ControlModeKind k = active_mode_kind_.load();
      kinova::JointTargetSink* sink = sink_for(k);
      // A kind with no joint sink (kTorque) still needs traj_ reset to idle; pos_ is
      // an inert placeholder there, because traj_bound_kind_ = k forces a rebind
      // before any position/impedance goal can be driven through it.
      traj_.emplace(sink ? *sink : static_cast<kinova::JointTargetSink&>(pos_), continuous_);
      traj_bound_kind_ = k;
      have_active = false;
      active_recovery_ = false;
      in_flight_.store(false);
      arm_limits_check();  // back to the idle hold
      JointFeedback fb;
      const bool ok = snap_.load(fb);
      q_meas = sampled_q(ok, fb.q, q_meas);  // never inject a phantom zero here of all places
      // Torque's safe-stop is gravity-comp hold, already restored by close_stream()
      // above -- it has no joint target to latch, so there is nothing to write.
      if (was_recovery && k == ControlModeKind::kPosition)
        pos_.hold_measured();
      else if (sink)
        sink->set_target(q_meas);  // hold at MEASURED q, not the last reference
    }
    // 0b) lifecycle half of the streaming deadline. The mode has already made the
    //     OUTPUT safe at 1 kHz (its own watchdog); this closes the session, latches
    //     the hold and lets trajectory goals back in. Stamped against t0_, the same
    //     origin session_.open()/admit() use -- a different origin would make the
    //     deadline meaningless.
    if (stream_open_.load() && session_.expired(secs_since(t0_)))
      close_stream(StreamCloseCause::kDeadlineExpired);
    // 0c) the OTHER way a streaming session must end: the pose path stopped
    //     converging. JointPositionMode has already frozen the reference at
    //     measured q at 1 kHz; without this the session stays OPEN, the deadline
    //     keeps refreshing off the client's own setpoints, and the client goes on
    //     streaming poses believing it is tracking -- the exact silent divergence
    //     ik_faulted() exists to prevent. Guarded on the RUNNING mode, not on the
    //     session's, because pos_ is the only mode that owns this flag.
    if (stream_open_.load() && active_mode_kind_.load() == ControlModeKind::kPosition &&
        pos_.ik_faulted())
      close_stream(StreamCloseCause::kIkFault);
    // 0d) compliant velocity/twist (#63): while a velocity-kind session runs in
    //     impedance, integrate the stored command into a leashed position
    //     reference and drive it into the mode -- the same mechanism
    //     JointVelocityMode runs inside compute() at 1 kHz, executed HERE
    //     because the client's send rate is irregular and the integration must
    //     not be. These writes also keep imp_'s own watchdog fresh, which is by
    //     design: the session deadline (0b above) is the staleness authority
    //     for these pairs, and its teardown latches the hold at measured q.
    if (stream_open_.load() && session_.control_mode() == ControlModeKind::kImpedance &&
        (session_.kind() == SetpointKind::kJointVelocity ||
         session_.kind() == SetpointKind::kEeTwist)) {
      JointFeedback fb;
      const bool ok = snap_.load(fb);
      have_q_meas = have_q_meas || ok;
      q_meas = sampled_q(ok, fb.q, q_meas);  // the leash needs MEASURED q, never a phantom zero
      std::lock_guard<PiMutex> l(stream_mtx_);
      // Re-checked under the lock: a close that landed since the test above has
      // already latched the hold, and one more target would overwrite it. The
      // KIND and MODE are re-read too: a close-plus-reopen that both landed in
      // the gap would otherwise have this tick integrate the dead session's
      // stale command into a different-kind session (review finding).
      // have_q_meas: before the FIRST good read, q_meas is the Zero
      // initializer and the leash would drag the reference toward the zero
      // posture (review finding) -- skip the tick, the mode keeps holding.
      if (stream_open_.load() && have_q_meas &&
          session_.control_mode() == ControlModeKind::kImpedance &&
          (session_.kind() == SetpointKind::kJointVelocity ||
           session_.kind() == SetpointKind::kEeTwist)) {
        JointVec qd = JointVec::Zero();
        if (session_.kind() == SetpointKind::kEeTwist) {
          {
            std::lock_guard<PiMutex> dl(dyn_mtx_);  // stream_mtx_ -> dyn_mtx_, never reversed
            pump_dyn_.jacobian(q_meas, sampler_J_);
          }
          stream_dls_.solve(sampler_J_, q_meas, stream_twist_cmd_, stream_dls_params_, continuous_,
                            qd);
        } else {
          qd = stream_qd_cmd_;
        }
        // Same cap the stiff velocity path runs: a wrong-units command gets
        // scaled to the URDF rating, loudly bounded instead of silently
        // integrated at whatever rate the leash lets it drag the arm.
        kinova::limit_joint_velocity(v_max_, qd);
        qd *= speed;  // global speed scale (#114), on the limited command as in the stiff path
        const JointVec q_ref_prev = stream_q_ref_;
        integrate_leashed_reference(stream_q_ref_, qd, tick_dt, q_meas, kinova::kVelocityRefMaxLead,
                                    continuous_, q_lower_, q_upper_);
        kinova::JointTarget t;
        t.q = stream_q_ref_;
        // Feed forward the rate the reference ACTUALLY advanced at, not the
        // commanded one. In free motion they are equal (no pulsing: the mode
        // holds this rate steady between writes). When the leash pins against
        // a blocked arm the achieved rate goes to zero, and the damper term
        // dies with it -- the commanded rate would keep a standing D*qd push
        // on top of the leash-bounded spring for as long as the client
        // streams, breaking the leash's "this bounds how hard the spring
        // pushes" contract (review finding).
        if (tick_dt > 0.0) {
          for (int i = 0; i < kinova::kNumJoints; ++i) {
            double step = stream_q_ref_[i] - q_ref_prev[i];
            if (continuous_[i]) step = kinova::wrap_to_pi(step);
            t.qd[i] = step / tick_dt;
          }
        }
        t.has_velocity = true;  // free feedforward: damp toward the achieved rate, not zero
        imp_.set_joint_target(t);
      }
    }
    // 0e) joint limits, on feedback newer than the moment the check was asked for, and
    //     only at rest: no goal running, no stream open, the link up, nothing latched.
    //     Cleared BEFORE reading what was asked for, so a request landing from here
    //     on is re-run, not lost. A q that is not finite is not a measurement.
    if (limits_check_pending_.load() && ready_.load() && !contact_latched() && !have_active &&
        !stream_open_.load()) {
      limits_check_pending_.store(false);
      uint64_t gen = 0;
      uint32_t after = 0;
      {
        std::lock_guard<PiMutex> l(limits_mtx_);
        gen = run_gen_;
        after = limits_check_after_;
      }
      JointFeedback fb;
      if (snap_.version() == after || !snap_.load(fb) || !fb.q.allFinite() ||
          !check_limits(fb.q, gen))
        limits_check_pending_.store(true);
    }
    // 1) drain inbox (only this thread touches traj_)
    for (;;) {
      Inbound in;
      {
        std::lock_guard<PiMutex> l(q_mtx_);
        if (inbox_.empty()) break;
        in = inbox_.front();
        inbox_.pop_front();
      }
      if (in.halted) {
        TrajectoryResult r;
        r.error_code = halt_result_code(in.why);
        r.error_string = halt_reason_string(in.why);
        settle_goal(in.id, in.recovery, r);
        continue;
      }
      if (in.cancel) {
        // A recovery belongs to no client, so no client's cancel ends it.
        if (active_recovery_) continue;
        // Abort the active goal and reset the executor to idle; the mode keeps
        // commanding its last reference, so the arm holds where it was.
        if (have_active) {
          TrajectoryResult r;
          r.error_code = result_code::kPreempted;
          action_.settle(active_id, r);
        }
        const ControlModeKind k = active_mode_kind_.load();  // ONE load: see the halt path
        kinova::JointTargetSink* sink = sink_for(k);
        traj_.emplace(sink ? *sink : static_cast<kinova::JointTargetSink&>(pos_), continuous_);
        traj_bound_kind_ = k;
        have_active = false;
        in_flight_.store(false);
        arm_limits_check();  // back to the idle hold
        continue;
      }
      if (in.recovery) {
        // Gated again: an e-stop, a trip, a drop or a reconnect can land between
        // the accept and now. Before the mode switch, so a refused one changes nothing.
        if (!recovery_allowed()) {
          finish_recovery();
          continue;
        }
        // The trajectory itself is built last (build_recovery, below), after any
        // mode settle, from a read taken then.
        in.goal = TrajectoryGoal{};
        in.goal.control_mode = ControlModeKind::kPosition;
        in.goal.preemption = Preemption::kLatestWins;
        in.goal.path_tolerance = JointVec::Constant(kRecoveryPathTolerance);
      } else if (const auto why = limits_refusal()) {
        // ACCEPTed before the limits check found a joint out (on_trajectory_goal
        // refuses it from then on).
        TrajectoryResult r;
        r.error_code = result_code::kInvalidGoal;
        r.error_string = *why;
        action_.settle(in.id, r);
        continue;
      }
      // A goal ACCEPTed before a stream opened, drained after. in_flight_ is set
      // HERE, not at accept time, so on_stream_open's in_flight_ check cannot see a
      // goal still sitting in inbox_ -- up to one sampler period (4 ms at 250 Hz)
      // wide. Executing it now would tick the trajectory into the very sink the
      // backend thread is streaming into: two writers, one double buffer, which is
      // exactly what the direct-write design says can never happen. Refuse instead.
      if (stream_open_.load()) {
        TrajectoryResult r;
        r.error_code = result_code::kInvalidGoal;
        r.error_string = "a streaming session opened before this goal could start";
        settle_goal(in.id, in.recovery, r);
        continue;
      }
      // Second-layer guard on the mode enum. on_trajectory_goal refuses kVelocity
      // and kTorque, but a backend may call on_trajectory_accepted without a
      // preceding accepted goal -- and the mode-switch branch below is binary, so
      // anything that is neither position nor impedance would be driven AS
      // position. Fail loud instead of silently mis-mapping.
      if (in.goal.control_mode != ControlModeKind::kPosition &&
          in.goal.control_mode != ControlModeKind::kImpedance) {
        TrajectoryResult r;
        r.error_code = result_code::kInvalidGoal;
        r.error_string = "trajectory execution supports position and impedance only";
        settle_goal(in.id, in.recovery, r);
        continue;
      }
      // Same second layer for the gains: this path is reachable without
      // on_trajectory_goal's accept-time checks (see the mode check above).
      // An out-of-enum profile would throw out of resolve_gains on THIS
      // thread, and unvalidated custom gains below the gravity floor would
      // reach the arm -- the exact #64 failure (review finding).
      if (in.goal.control_mode == ControlModeKind::kImpedance &&
          (!known_profile(in.goal.gains.profile) ||
           (in.goal.gains.profile == GainsProfile::kCustom &&
            !validate_custom(in.goal.gains.custom).ok))) {
        TrajectoryResult r;
        r.error_code = result_code::kInvalidGoal;
        r.error_string = "gains failed validation at execution";
        settle_goal(in.id, in.recovery, r);
        continue;
      }
      // Rebind unless BOTH agree with the goal. A streaming session moves
      // active_mode_kind_ from the backend thread without touching traj_ (which
      // only this thread may rebuild), so the two can disagree in either
      // direction and each one alone is a silent mis-mapping:
      //   * != traj_bound_kind_ only: a kPosition goal after a kImpedance stream
      //     skips the rebind, so traj_ drives pos_ while the executor runs imp_.
      //   * != active_mode_kind_ only: a goal in the mode the executor already
      //     runs skips the rebind, so traj_ keeps writing the previous sink.
      // Either way the arm sits still and the goal settles SUCCESSFUL. Testing
      // both makes the rebind a no-op at worst.
      // NOTE: gains are applied when the goal STARTS RUNNING, after submit
      // accepts (below) -- not here at drain. Applying at drain mutated the
      // RUNNING goal's compliance for a goal rejected two checks later (review
      // finding), so kSessionDefault means "the default when the goal runs".
      //
      // Queueing is disabled (#84): a QUEUE goal behind an active one is
      // refused HERE, ahead of the mode block, so it is reported as a queue
      // refusal whatever mode it asks for and never reaches submit().
      if (have_active && in.goal.preemption == Preemption::kQueue) {
        TrajectoryResult r;
        r.error_code = result_code::kInvalidGoal;
        r.error_string =
            "queueing is disabled: wait for the active goal to finish, preempt it with "
            "LATEST_WINS, or send one goal through all waypoints";
        settle_goal(in.id, in.recovery, r);
        continue;
      }
      // Second layer under on_trajectory_goal's timestamp check, also ahead of
      // the mode block so a refused goal never switches the mode.
      if (!valid_timestamps(in.goal.trajectory)) {
        TrajectoryResult r;
        r.error_code = result_code::kInvalidGoal;
        r.error_string =
            "waypoint timestamps must be finite and at least kMinSegmentSpanSec (10 ns) apart";
        settle_goal(in.id, in.recovery, r);
        continue;
      }
      if (in.goal.control_mode != traj_bound_kind_ ||
          in.goal.control_mode != active_mode_kind_.load()) {
        if (have_active) {  // cross-mode goal slipped past the accept-time pre-check (in_flight_
                            // lag); a mode change requires the arm at rest
          TrajectoryResult r;
          r.error_code = result_code::kInvalidGoal;
          r.error_string = "mode change while a trajectory is in flight";
          settle_goal(in.id, in.recovery, r);
          continue;
        }
        if (in.goal.control_mode == ControlModeKind::kImpedance) {
          exec_.request_mode(&imp_);
          traj_.emplace(imp_, continuous_);  // no-op in the executor if already active
          active_mode_kind_.store(ControlModeKind::kImpedance);
        } else {
          exec_.request_mode(&pos_);
          traj_.emplace(pos_, continuous_);
          active_mode_kind_.store(ControlModeKind::kPosition);
        }
        traj_bound_kind_ = in.goal.control_mode;
        std::this_thread::sleep_for(  // let the RT loop adopt + on_enter settle
            std::chrono::duration_cast<clock::duration>(
                std::chrono::duration<double>(cfg_.mode_settle_s)));
      }
      // A halt that landed since this goal was popped (above all during the mode
      // settle, which can span a whole contact trip and clear) did not mark it.
      // Settle it with the halt's reason rather than submit it: one tick would
      // write its first sample into the mode now running, e.g. the post-clear hold
      // at wherever the arm floated to. Step 0 does the rest next iteration.
      {
        bool halted = false;
        HaltReason why = HaltReason::kOwnershipRevoked;
        {
          std::lock_guard<PiMutex> l(q_mtx_);
          halted = halt_pending_;
          why = halt_reason_;
        }
        if (halted) {
          TrajectoryResult r;
          r.error_code = halt_result_code(why);
          r.error_string = halt_reason_string(why);
          settle_goal(in.id, in.recovery, r);
          continue;
        }
      }
      if (in.recovery) {
        if (!build_recovery(in, q_meas)) {
          finish_recovery();
          continue;
        }
        have_q_meas = true;
      }
      const SubmitResult sr =
          traj_->submit(in.goal.trajectory, in.goal.control_mode, in.goal.preemption,
                        in.goal.path_tolerance, in.goal.speed_scale);
      if (sr != SubmitResult::kAccepted) {
        TrajectoryResult r;
        r.error_code = result_code::kInvalidGoal;
        r.error_string = sr == SubmitResult::kRejectedSpeedScale
                             ? "speed_scale outside [kMinSpeedScale, 1.0]: refused, not clamped"
                             : "rejected by executor";
        settle_goal(in.id, in.recovery, r);
        continue;
      }
      if (!have_active) {
        // idle -> active: the executor adopts immediately regardless of preemption.
        // EVERY impedance goal applies its resolved gains as it starts -- mode
        // switch or not. No goal's gains outlive it: the next bare goal
        // resolves kSessionDefault and overwrites them.
        if (in.goal.control_mode == ControlModeKind::kImpedance)
          apply_impedance_gains(in.goal.gains);
        active_id = in.id;
        have_active = true;
        active_recovery_ = in.recovery;
        if (!in.recovery) startup_jog_eligible_.store(false);  // no unprompted motion after work
        in_flight_.store(true);
      } else {
        // kLatestWins (kQueue behind an active goal was refused above):
        // preempt the active goal.
        {
          TrajectoryResult r;
          r.error_code = result_code::kPreempted;
          settle_goal(active_id, active_recovery_, r);
        }
        active_recovery_ = in.recovery;
        // The latest-wins goal takes over at the next cycle boundary: its
        // gains are the running tuning from here.
        if (in.goal.control_mode == ControlModeKind::kImpedance)
          apply_impedance_gains(in.goal.gains);
        active_id = in.id;
      }
    }
    // 2) tick the active trajectory
    if (traj_->is_active()) {
      JointFeedback fb;
      const bool ok = snap_.load(fb);  // sequence the read; don't rely on arg eval order
      have_q_meas = have_q_meas || ok;
      q_meas = sampled_q(ok, fb.q, q_meas);  // failed read -> reuse last-good q (no phantom zero)
      const ExecStatus st = traj_->tick(secs_since(t0), q_meas, speed);
      if (!active_recovery_) {
        TrajectoryFeedback fbk;
        fbk.actual = q_meas;
        fbk.fraction_complete = st.fraction;
        action_.publish_feedback(active_id, fbk);
      }
      if (st.completed && have_active) {
        if (active_recovery_) {
          // The executor leaves its last sample latched as the target. For a
          // recovery that did not get there (blocked, or ended by the divergence
          // guard) that target is still ahead of the joint, and the arm would go
          // to it, at the mode's ordinary speed, the moment the obstruction went.
          // Hold where the arm is instead. A read that failed counts as not there.
          bool arrived = false;
          if (st.error_code == ExecStatus::kOk) {
            std::lock_guard<PiMutex> l(limits_mtx_);
            arrived = recovery_arrived(ok, q_meas, recovery_target_, q_lower_, q_upper_);
          }
          if (!arrived) pos_.hold_measured();
        }
        TrajectoryResult r;
        r.error_code = (st.error_code == ExecStatus::kPathToleranceViolated)
                           ? result_code::kPathToleranceViolated
                           : result_code::kSuccessful;
        settle_goal(active_id, active_recovery_, r);
        have_active = false;
        active_recovery_ = false;
        in_flight_.store(false);
        arm_limits_check();  // back to the idle hold
      }
    }
    std::this_thread::sleep_for(std::chrono::duration_cast<clock::duration>(period));
  }
}

// on_trajectory_goal (backend thread): fast pre-check only, no executor mutation.
GoalResponse Supervisor::on_trajectory_goal(const TrajectoryGoal& g) {
  if (!ready_.load()) return GoalResponse::kReject;               // faulted or reconnecting
  if (contact_latched()) return GoalResponse::kReject;            // stopped on contact
  if (limits_refusal()) return GoalResponse::kReject;             // a joint past a limit
  if (stream_open_.load()) return GoalResponse::kReject;          // a stream owns the arm
  if (g.trajectory.points.empty()) return GoalResponse::kReject;  // INVALID_GOAL
  // Non-finite stamps, or waypoints under kMinSegmentSpanSec apart.
  if (!valid_timestamps(g.trajectory)) return GoalResponse::kReject;
  // Refused below kMinSpeedScale, not just at/below zero: effective_scale()
  // floors there internally, and accepting a request slower than the floor
  // would silently RUN it faster than asked -- the clamp this feature's
  // posture forbids. The floor must be unreachable from outside.
  if (!std::isfinite(g.speed_scale) || g.speed_scale < kMinSpeedScale || g.speed_scale > 1.0)
    return GoalResponse::kReject;  // out-of-range scale ([kMinSpeedScale, 1.0]); reason surfaces at
                                   // the ROS boundary
  if (g.control_mode == ControlModeKind::kVelocity || g.control_mode == ControlModeKind::kTorque) {
    return GoalResponse::kReject;  // trajectory execution is position/impedance only
  }
  // An out-of-enum profile byte must die here: resolve_gains on it throws on
  // the sampler thread, where nothing catches (std::terminate mid-motion).
  if (!known_profile(g.gains.profile)) return GoalResponse::kReject;
  // Gains that cannot act are a caller bug -- reject loudly, don't ignore.
  if (g.control_mode == ControlModeKind::kPosition &&
      g.gains.profile != GainsProfile::kSessionDefault)
    return GoalResponse::kReject;
  // Custom gains are bounds-checked at ACCEPT, so a bad request dies with the
  // goal response instead of reaching the arm (#64).
  if (g.control_mode == ControlModeKind::kImpedance && g.gains.profile == GainsProfile::kCustom &&
      !validate_custom(g.gains.custom).ok)
    return GoalResponse::kReject;
  // in_flight_ implies a goal is running, so a stream cannot be open and
  // active_mode_kind_ is one of the same two kinds g.control_mode was just
  // filtered to. Reading it directly keeps ONE record of the running mode.
  if (in_flight_.load() && g.control_mode != active_mode_kind_.load())
    return GoalResponse::kReject;  // mode-change-while-moving
  return GoalResponse::kAccept;
}
void Supervisor::on_trajectory_accepted(const GoalId& id, const TrajectoryGoal& g) {
  std::lock_guard<PiMutex> l(q_mtx_);
  // The goal and accepted callbacks are separate, and the link can drop between
  // them. on_link_state stores ready_ = false before on_halt takes q_mtx_, so
  // either this push lands first and on_halt marks it halted, or this sees the
  // link down. Either way the client gets a result and the arm never runs it.
  // The contact latch works the same way (the sampler's edge halt takes q_mtx_)
  // and is checked first: its recovery, a clear, is the one the client needs.
  if (contact_latched())
    inbox_.push_back({id, g, false, true, HaltReason::kContact});
  else if (!ready_.load())
    inbox_.push_back({id, g, false, true, HaltReason::kArmUnavailable});
  else
    inbox_.push_back({id, g, false});
}
CancelResponse Supervisor::on_trajectory_cancel(const CancelRequest& c) {
  std::lock_guard<PiMutex> l(q_mtx_);
  inbox_.push_back({c.id, {}, true});
  return CancelResponse::kAccept;
}
// on_link_state (ArmLink's thread). Leaving kRunning: ArmLink's executor run has
// already returned, so nothing is commanding. Refuse new work FIRST, then halt:
// settle the goals, close the stream, stop stamping the gripper. Then line the
// next run up to adopt position mode -- on_enter seeds it from fresh feedback and
// drops every old target, which is what makes the arm hold where it IS after the
// outage rather than where it was. Entering kRunning only re-admits work.
void Supervisor::on_link_state(kinova::LinkState s) {
  if (s == kinova::LinkState::kRunning) {
    // A run start: nothing is admitted until the limits are checked on this run's
    // first feedback. Before ready_, so no goal sees the link up and the old check.
    arm_limits_check(true);
    ready_.store(true);
    return;
  }
  // A fault before the first check rules the startup jog out: after a fault there
  // is no unprompted motion.
  if (s == kinova::LinkState::kFaulted) startup_jog_eligible_.store(false);
  if (!ready_.exchange(false)) return;  // already down: one halt per outage
  // Halt BEFORE recording the switch to position: close_stream() tears down the
  // stream's own (still recorded) mode -- its hold, its watchdog.
  on_halt(HaltReason::kArmUnavailable);
  active_mode_kind_.store(ControlModeKind::kPosition);
  exec_.request_mode(&pos_);
}

// on_halt (backend thread): latch + flush the queue, nothing else. The sampler owns
// traj_ and settle(), so the control action happens there -- which keeps
// settle-exactly-once true by construction rather than by careful reasoning.
void Supervisor::on_halt(HaltReason r) {
  // Stop admitting setpoints BEFORE the hold is latched. A contact stop has its own
  // cause: the client's recovery is a clear, not a re-open.
  close_stream(r == HaltReason::kContact ? StreamCloseCause::kContact : StreamCloseCause::kHalted);
  // Spec decision 5: stop stamping, do NOT command open. Opening is a motion, and
  // e-stop means stop moving; the 2F-85 self-locks, so ceasing to command holds the
  // grip. Deliberately not a "safe" open -- anything held stays held rather than
  // being dropped from wherever the arm happened to be.
  if (grip_) {
    // Under stream_mtx_, as on_gripper_setpoint's set_target is: a setpoint
    // racing the halt then lands either before the release or not at all.
    std::lock_guard<PiMutex> gl(stream_mtx_);
    grip_->release();
  }
  std::lock_guard<PiMutex> l(q_mtx_);
  // A halt must never sit behind queued trajectories, but they were ACCEPTed:
  // settle them (the sampler, after the halt) rather than drop them, or their
  // clients wait for a result forever. Queued cancels have nothing left to do.
  for (auto it = inbox_.begin(); it != inbox_.end();) {
    if (it->cancel) {
      it = inbox_.erase(it);
    } else {
      if (!it->halted) {
        it->halted = true;
        it->why = r;
      }
      ++it;
    }
  }
  // A pending contact halt keeps its reason: a second halt landing before the
  // sampler takes it (an ArmLink drop, an e-stop) must not turn -11 into -9.
  if (!(halt_pending_ && halt_reason_ == HaltReason::kContact)) halt_reason_ = r;
  halt_pending_ = true;
}

// EXPLICIT over all four kinds rather than a binary "impedance or else". The old
// fall-through mapped kTorque and kVelocity onto pos_, so a halt during a torque
// stream wrote its hold into a mode the executor is not running -- silently a
// no-op. nullptr says "this kind has no joint target" out loud:
//   * kTorque   -- its safe-stop IS gravity-comp hold (spec decision 6), which
//                  close_stream() produces by restoring the mode's own timeout.
//   * kVelocity -- JointVelocityMode is deliberately not a JointTargetSink: it has
//                  no position target, only a velocity one. Its own safe-stop is
//                  zero velocity, latched in close_stream() directly, not through
//                  this map.
// A switch with no default makes adding a kind a compile error, not a silent case.
kinova::JointTargetSink* Supervisor::sink_for(ControlModeKind k) {
  switch (k) {
    case ControlModeKind::kPosition:
      return &pos_;
    case ControlModeKind::kImpedance:
      return &imp_;
    case ControlModeKind::kTorque:
      return nullptr;
    case ControlModeKind::kVelocity:
      return nullptr;
  }
  return nullptr;
}
// The pose-target sink a control mode kind owns, EXPLICIT for the same reason
// sink_for is: an inline "impedance or else" ternary here would recreate exactly
// the binary mapping sink_for's own comment records as having been wrong before.
kinova::PoseTargetSink* Supervisor::pose_sink_for(ControlModeKind k) {
  switch (k) {
    case ControlModeKind::kImpedance:
      return &imp_;
    case ControlModeKind::kPosition:
      return &pos_;  // Plan 2: position gained IK
    case ControlModeKind::kVelocity:
    case ControlModeKind::kTorque:
      return nullptr;
  }
  return nullptr;
}
void Supervisor::apply_impedance_gains(const ImpedanceGains& s) {
  std::lock_guard<PiMutex> l(gains_mtx_);
  imp_.set_gains(resolve_gains(s, session_default_params_));
}
// Sets the SESSION DEFAULT -- what kSessionDefault resolves to from now on. It
// deliberately touches no live mode: a running impedance session keeps the
// tuning it opened with (open-time-only semantics, spec open item resolved);
// the next bare command picks the new default up.
GainsResult Supervisor::on_set_gains(const GainsRequest& r) {
  if (!known_profile(r.spec.profile))
    return {false, "unknown gains profile: expected soft, medium, stiff or custom"};
  if (r.spec.profile == GainsProfile::kSessionDefault)
    return {false, "set_gains needs a named profile or custom gains"};
  if (r.spec.profile == GainsProfile::kCustom) {
    const GainsCheck c = validate_custom(r.spec.custom);
    if (!c.ok) return {false, c.message};
  }
  std::lock_guard<PiMutex> l(gains_mtx_);
  session_default_params_ = resolve_gains(r.spec, session_default_params_);
  return {true, ""};
}
SpeedResult Supervisor::on_set_speed_override(const SpeedOverrideRequest& r) {
  return set_speed_override(r.scale);
}
SpeedResult Supervisor::set_speed_override(double s) {
  if (!std::isfinite(s)) return {false, "speed override must be finite"};
  // Same floor as on_trajectory_goal, and for the same reason: below
  // kMinSpeedScale, effective_scale()'s internal clamp would silently run the
  // arm FASTER than the caller asked for. Refuse it here too, so the floor is
  // unreachable from outside at either accept site.
  if (s < kMinSpeedScale || s > 1.0)
    return {false, "speed override must be in [" + std::to_string(kMinSpeedScale) + ", 1.0]; got " +
                       std::to_string(s)};
  // No direction check: anyone may raise or lower the global scale (#114). The
  // sampler slews toward it, so a raise still ramps instead of stepping.
  speed_override_.store(s);
  return {true, ""};
}
ContactThresholdsResult Supervisor::on_set_contact_thresholds(const ContactThresholdsRequest& r) {
  if (!contact_) return {false, "contact detection not available"};
  std::lock_guard<PiMutex> l(contact_mtx_);
  JointVec theta;
  const ThresholdCheck c = resolve_contact(r, contact_profiles_, theta);
  if (!c.ok) return {false, c.message, contact_profile_, contact_theta_};
  contact_->set_thresholds(theta);
  contact_profile_ = r.profile;
  contact_theta_ = theta;
  return {true, "", contact_profile_, contact_theta_};
}
ContactState Supervisor::on_query_contact() {
  ContactState s;
  if (!contact_) return s;
  s.enabled = true;
  ContactStatus st;
  const bool whole = contact_->status(st);
  std::lock_guard<PiMutex> l(contact_mtx_);
  s.profile = contact_profile_;
  // A torn read holds a mix of two cycles: report the last whole one.
  if (whole) contact_status_ = st;
  s.status = contact_status_;
  return s;
}
// The executor adopts only a PENDING request after a clear, and requests made
// before the trip were consumed or overwritten. Position is requested before
// request_clear, so it is already pending when the monitor unlatches; requested
// after, the RT loop could unlatch in between and run a stale request (or float) for
// a cycle. The halt covers
// a latch the sampler has not seen yet (it can be blind for a mode settle): without
// it a goal ACCEPTed before the trip would start running after the clear.
// Otherwise it is a no-op repeat.
bool Supervisor::clear_contact() {
  if (!contact_) return false;
  std::lock_guard<PiMutex> l(contact_mtx_);
  if (!contact_->latched()) return false;
  on_halt(HaltReason::kContact);
  active_mode_kind_.store(ControlModeKind::kPosition);
  exec_.request_mode(&pos_);
  contact_->request_clear();
  contact_cleared_.store(true);
  startup_jog_eligible_.store(false);  // never an unprompted motion after a clear
  arm_limits_check();                  // the arm may have floated out while latched
  return true;
}
ArmState Supervisor::on_query_state() {
  ArmState s;
  state_snap_.load(s);
  return s;
}

void Supervisor::on_gripper_setpoint(const GripperSetpoint& s) {
  if (!grip_) return;  // no gripper on this robot: a no-op, not an error
  // Matches the six arm-setpoint siblings: GripperController::set_target is
  // documented as belonging to ONE non-RT thread (its double-buffer write is not
  // itself thread-safe against a second concurrent writer), and nothing upstream
  // of Supervisor guarantees that today -- an Arbiter happens to serialise via its
  // own mutex, but two of the three in-tree wirings have no Arbiter, and a
  // multi-threaded ROS2 executor could call in from two callback threads at once.
  // stream_mtx_ is reused rather than adding a second lock. on_halt releases the
  // gripper under it too, so this never nests with another lock.
  std::lock_guard<PiMutex> l(stream_mtx_);
  // While the arm is down, a setpoint would re-arm stamping that the halt
  // released, and the gripper would move on its own at recovery. Dropped. Checked
  // under the lock: on_link_state clears ready_ before on_halt's release. The
  // same while the contact latch is set: nothing moves until a clear.
  if (!ready_.load() || contact_latched()) return;
  grip_->set_target(s.command);
}

GripperState Supervisor::on_query_gripper() {
  GripperState g;
  // present stays false. This is "no controller wired" (a robot built without a
  // gripper), not "no gripper attached" (present's other, hardware-detected meaning
  // from KortexTransport/SimTransport) -- the two are conflated here deliberately:
  // both cases mean there is nothing to report, and a caller has no use for telling
  // "unwired" apart from "unattached".
  if (!grip_) return g;
  JointFeedback fb;
  if (!snap_.load(fb)) return g;  // a torn read reports absent rather than garbage
  g.position = fb.gripper.position;
  g.effort = fb.gripper.effort;
  g.current = fb.gripper.current;
  g.present = fb.gripper.present;
  // NOTE the asymmetry with ArmState::stamp_s: that one is SAMPLE time, set once
  // inside the pump when fb was captured. This is QUERY time, computed here, on
  // whatever fb the last pump cycle happened to leave in snap_ -- same field name,
  // different meaning on two adjacent structs. Also: if called before start(), t0_
  // is still default-constructed, so this returns time-since-boot, not 0.
  g.stamp_s = secs_since(t0_);
  return g;
}

// Every accessor below is an atomic load, so this needs no lock and is safe to call
// from any thread -- which is the point: it is the only way a backend can tell an
// expired session from a live one.
StreamStatus Supervisor::on_query_stream() {
  return {session_.is_open(), session_.kind(), session_.control_mode(), session_.timeout_s(),
          session_.rejected_count()};
}

StreamOpenResult Supervisor::on_stream_open(const StreamOpenRequest& r) {
  if (!ready_.load()) return {false, result_code::kStreamRejected, "arm not ready"};
  if (contact_latched()) return {false, result_code::kContactStop, kContactRefusal};
  if (const auto why = limits_refusal()) return {false, result_code::kStreamRejected, *why};
  if (in_flight_.load())
    return {false, result_code::kStreamRejected, "a trajectory goal is in flight"};
  // The next three checks are DELIBERATELY duplicated in StreamingSession::open.
  // Here they refuse a bad request BEFORE a pointless mode switch and before a
  // watchdog is re-armed on the strength of it; there they run again because the
  // session is the authority on its own lifecycle and must not depend on its caller
  // having filtered. Not an oversight -- do not delete either copy.
  if (stream_open_.load())
    return {false, result_code::kStreamRejected, "a session is already open; close it first"};
  if (r.timeout_s <= 0.0)
    return {false, result_code::kStreamRejected,
            "timeout_s must be > 0: an unbounded stream has no safe-stop"};
  if (!pair_supported(r.kind, r.control_mode))
    return {false, result_code::kStreamRejected, "unsupported (setpoint kind, control mode) pair"};
  if (!known_profile(r.gains.profile))
    return {false, result_code::kStreamRejected,
            "unknown gains profile: expected session-default, soft, medium, stiff or custom"};
  // Gains that cannot act are a caller bug -- reject loudly, don't ignore.
  if (r.control_mode != ControlModeKind::kImpedance &&
      r.gains.profile != GainsProfile::kSessionDefault)
    return {false, result_code::kStreamRejected, "gains supplied for a non-impedance stream"};
  if (r.control_mode == ControlModeKind::kImpedance && r.gains.profile == GainsProfile::kCustom) {
    const GainsCheck c = validate_custom(r.gains.custom);
    if (!c.ok) return {false, result_code::kStreamRejected, c.message};
  }
  // NOTE: the gains are applied AFTER session_.open accepts, below. Applying
  // here looked harmless but mutated a live impedance HOLD on a refused open
  // (review finding): the hold keeps running under gains of a session that
  // never existed. Setpoints only land once stream_open_ is true, so applying
  // after acceptance still precedes the first setpoint-driven cycle.

  // Switch modes BEFORE the session is marked open, so no setpoint can land mid-switch.
  const ControlModeKind want = r.control_mode;
  if (want != active_mode_kind_.load()) {
    if (want == ControlModeKind::kImpedance)
      exec_.request_mode(&imp_);
    else if (want == ControlModeKind::kTorque)
      exec_.request_mode(&tau_);
    else if (want == ControlModeKind::kVelocity)
      exec_.request_mode(&vel_);
    else
      exec_.request_mode(&pos_);
    active_mode_kind_.store(want);
    std::this_thread::sleep_for(std::chrono::duration_cast<clock::duration>(
        std::chrono::duration<double>(cfg_.mode_settle_s)));
  }
  // Serialised against close_stream()'s teardown, and taken AFTER the settle sleep
  // so an e-stop's halt never waits on it. On the designed hiccup-recovery path
  // (expiry closes the session, the client immediately re-opens) an in-flight close
  // would otherwise land its set_command_timeout(-1.0) on the FRESHLY opened
  // session, silently downgrading its watchdog to the mode default.
  std::lock_guard<PiMutex> l(stream_mtx_);
  // The link may have dropped during the settle sleep. Its halt found no stream to
  // close and lined position up for the next run, which the switch above may have
  // overridden. Refuse, and line position up again. Checked under the lock: a drop
  // after this point finds the session open and closes it.
  if (!ready_.load()) {
    active_mode_kind_.store(ControlModeKind::kPosition);
    exec_.request_mode(&pos_);
    return {false, result_code::kStreamRejected, "arm not ready"};
  }
  // Same for a trip during the settle sleep: the edge halt found no stream to
  // close. The executor ignores the switch while latched; clear_contact requests
  // position. Checked under the lock: a trip after this point closes the session.
  if (contact_latched()) return {false, result_code::kContactStop, kContactRefusal};
  // And for a limits check that ran during the settle (a run start).
  if (const auto why = limits_refusal()) return {false, result_code::kStreamRejected, *why};
  if (active_mode_kind_.load() != want)  // a goal or another open switched it meanwhile
    return {false, result_code::kStreamRejected, "the mode changed during the open; retry"};
  // One deadline, pushed into the mode so it can make the OUTPUT safe at 1 kHz
  // while the session handles lifecycle at sampler rate. set_command_timeout is
  // CommandWatchdog::arm under the hood -- see Task 4.
  if (want == ControlModeKind::kPosition)
    pos_.set_command_timeout(r.timeout_s);
  else if (want == ControlModeKind::kImpedance)
    imp_.set_command_timeout(r.timeout_s);
  else if (want == ControlModeKind::kTorque)
    tau_.set_command_timeout(r.timeout_s);
  else if (want == ControlModeKind::kVelocity)
    vel_.set_command_timeout(r.timeout_s);

  // Compliant velocity/twist (#63): the SAMPLER integrates, so seed its state
  // here, before the session becomes visible -- reference at measured q (the
  // first tick holds) and no stored command (a session that opens and says
  // nothing must not resume a velocity someone streamed last session). On a
  // torn first snapshot read, the mode's own reference is the honest fallback,
  // never a phantom zero. Harmless if session_.open refuses below: the sampler
  // only reads this state while a session is open.
  if (want == ControlModeKind::kImpedance &&
      (r.kind == SetpointKind::kJointVelocity || r.kind == SetpointKind::kEeTwist)) {
    JointFeedback fb;
    stream_q_ref_ = snap_.load(fb) ? fb.q : imp_.reference();
    stream_qd_cmd_.setZero();
    stream_twist_cmd_.setZero();
  }

  const StreamOpenResult res = session_.open(r, secs_since(t0_));
  if (!res.accepted) {
    // Refused AFTER the mode switch and the re-arm: hand the mode straight back to
    // its own supervision rather than leaving an armed watchdog with no session
    // behind it. (-1.0 restores the configured default; 0.0 would disable it.)
    if (want == ControlModeKind::kPosition)
      pos_.set_command_timeout(-1.0);
    else if (want == ControlModeKind::kImpedance)
      imp_.set_command_timeout(-1.0);
    else if (want == ControlModeKind::kTorque)
      tau_.set_command_timeout(-1.0);
    else if (want == ControlModeKind::kVelocity)
      vel_.set_command_timeout(-1.0);
    return res;
  }
  // The session exists from here on: its gains become the live tuning now,
  // before any setpoint can land (stream_open_ below is what admits them).
  if (r.control_mode == ControlModeKind::kImpedance) apply_impedance_gains(r.gains);
  startup_jog_eligible_.store(false);  // work has started: no unprompted motion after it
  stream_open_.store(true);            // marked LAST
  return res;
}

void Supervisor::on_stream_close(const StreamCloseRequest&) {
  close_stream(StreamCloseCause::kClientRequest);
}

// One teardown, four callers: graceful close, deadline expiry, IK fault, on_halt.
void Supervisor::close_stream(StreamCloseCause cause) {
  // Taken BEFORE the exchange so the whole teardown is atomic against a re-open:
  // otherwise a close that had already marked the session shut could still be
  // running its disarm when on_stream_open re-armed the watchdog, and would then
  // overwrite it. Also keeps in-flight setpoints out of the hold latch.
  std::lock_guard<PiMutex> l(stream_mtx_);
  if (!stream_open_.exchange(false)) return;  // marked FIRST: setpoints are refused from here
  close_cause_.store(cause);
  session_.close();
  // Latch the safe state EXPLICITLY rather than relying on what each mode happens
  // to do when its watchdog is disarmed: impedance stays frozen at measured q,
  // position would resume slewing toward the last streamed target. The spec gives
  // the session the lifecycle, so the teardown owns the hold. Written before the
  // disarm below so the mode never sees an un-held cycle.
  const ControlModeKind running = active_mode_kind_.load();
  if (kinova::JointTargetSink* sink = sink_for(running)) {
    JointFeedback fb;
    const bool ok = snap_.load(fb);
    if (!ok && !have_hold_q_) {
      // FIRST close and a failed Seqlock read: there is no last-good q yet. Skipping
      // the hold here is not an option -- position mode would disarm, un-stale, and
      // slew back toward the last streamed setpoint AFTER the session closed. The
      // running mode's own reference is always valid, so hold there instead.
      stream_hold_q_ =
          (running == ControlModeKind::kImpedance) ? imp_.reference() : pos_.reference();
    }
    stream_hold_q_ = sampled_q(ok, fb.q, stream_hold_q_);  // no phantom zero, ever
    have_hold_q_ = true;
    sink->set_target(stream_hold_q_);  // hold at MEASURED q
  }
  // Velocity mode has no joint target to hold either, but unlike torque its
  // safe-stop is not "restore the default and let it ramp" -- it is zero velocity,
  // commanded directly, so a closed session can never leave the arm coasting on
  // its last streamed velocity.
  if (running == ControlModeKind::kVelocity) vel_.set_velocity_target(JointVec::Zero());
  // Hand the mode back to its OWN supervision: a negative argument restores the
  // mode's configured cmd_timeout_s. Passing 0.0 would disable the watchdog
  // outright and silently destroy a timeout somebody set at construction.
  // Torque mode has no joint target to hold; restoring its default is what makes
  // it safe, by ramping the feedforward to zero, i.e. gravity-comp hold.
  if (running == ControlModeKind::kPosition) pos_.set_command_timeout(-1.0);
  if (running == ControlModeKind::kImpedance) imp_.set_command_timeout(-1.0);
  if (running == ControlModeKind::kTorque) tau_.set_command_timeout(-1.0);
  if (running == ControlModeKind::kVelocity) vel_.set_command_timeout(-1.0);
  // Re-arm the IK latch. on_enter is otherwise its only reset, and on_stream_open
  // re-enters a mode only when the KIND changes -- so without this, one IK fault
  // would make every future kEePose/kPosition session close on its first sampler
  // tick, for the life of the process. Written after the hold above, by which point
  // the mode's target source is a joint target and no further solve can re-latch
  // it. Unconditional: pos_ owns the flag whichever mode was running.
  pos_.clear_ik_fault();
  arm_limits_check();  // back to the idle hold
}

// Each setpoint admits through the session, then writes the sink DIRECTLY from this
// (backend) thread. Sound because sessions and trajectory goals are mutually
// exclusive, so the sampler writes no targets while a session is open.
void Supervisor::on_setpoint_joint_position(const JointSetpoint& s) {
  std::lock_guard<PiMutex> l(stream_mtx_);
  if (!session_.admit(SetpointKind::kJointPosition, secs_since(t0_))) return;
  // sink_for() is the ONE map from mode kind to joint sink -- the same one the halt
  // and close paths use. The old binary "impedance or else" was correct only because
  // pair_supported (another translation unit) confines kJointPosition to position and
  // impedance; safety must not depend on a table somewhere else. nullptr here means
  // the running mode has no joint target, so the setpoint is dropped rather than
  // written into a mode the executor is not running.
  if (kinova::JointTargetSink* sink = sink_for(session_.control_mode())) sink->set_target(s.values);
}
void Supervisor::on_setpoint_pose(const PoseSetpoint& s) {
  std::lock_guard<PiMutex> l(stream_mtx_);
  if (!session_.admit(SetpointKind::kEePose, secs_since(t0_))) return;
  // nullptr means the running mode has no pose sink, so the setpoint is dropped
  // rather than written into a mode the executor is not running.
  if (kinova::PoseTargetSink* sink = pose_sink_for(session_.control_mode()))
    sink->set_target(s.pose);
}
void Supervisor::on_setpoint_joint_torque(const JointSetpoint& s) {
  std::lock_guard<PiMutex> l(stream_mtx_);
  if (!session_.admit(SetpointKind::kJointTorque, secs_since(t0_))) return;
  tau_.set_torque(s.values);
}
// The two velocity kinds have TWO homes (streaming_session.cpp's pair table):
// kVelocity writes the mode's sink directly, exactly as before. kImpedance only
// STORES the command -- the sampler is the one writer of imp_'s joint target
// while such a session is open (it integrates at its own fixed rate; writing
// here too would put two writers on one single-writer double buffer).
void Supervisor::on_setpoint_joint_velocity(const JointSetpoint& s) {
  std::lock_guard<PiMutex> l(stream_mtx_);
  if (!session_.admit(SetpointKind::kJointVelocity, secs_since(t0_))) return;
  if (session_.control_mode() == ControlModeKind::kVelocity)
    vel_.set_velocity_target(s.values);
  else if (session_.control_mode() == ControlModeKind::kImpedance)
    stream_qd_cmd_ = s.values;
}
void Supervisor::on_setpoint_twist(const TwistSetpoint& s) {
  std::lock_guard<PiMutex> l(stream_mtx_);
  if (!session_.admit(SetpointKind::kEeTwist, secs_since(t0_))) return;
  if (session_.control_mode() == ControlModeKind::kVelocity)
    vel_.set_twist_target(s.twist);
  else if (session_.control_mode() == ControlModeKind::kImpedance)
    stream_twist_cmd_ = s.twist;
}

// --- Joint limits --------------------------------------------------------------

void Supervisor::settle_goal(const GoalId& id, bool recovery, const TrajectoryResult& r) {
  if (recovery)
    finish_recovery();
  else
    action_.settle(id, r);
}

// Under limits_mtx_, so the version and the generation move together and the
// sampler reads a pair that belongs to one request.
void Supervisor::arm_limits_check(bool run_start) {
  std::lock_guard<PiMutex> l(limits_mtx_);
  limits_check_after_ = snap_.version();
  if (run_start) ++run_gen_;
  limits_check_pending_.store(true);
}

bool Supervisor::limits_checked() {
  std::lock_guard<PiMutex> l(limits_mtx_);
  return checked_gen_ == run_gen_;
}

void Supervisor::set_limits_locked(const JointVec& overshoot) {
  limits_.overshoot = overshoot;
  limits_.to_go.setZero();
  limits_.state = any_out(overshoot) ? JointLimitsState::kOutOfLimits : JointLimitsState::kWithin;
  limits_.message = out_of_limits_message(overshoot);
}

bool Supervisor::check_limits(const JointVec& q, uint64_t gen) {
  const JointVec o = limit_overshoot(q, q_lower_, q_upper_);
  {
    std::lock_guard<PiMutex> l(limits_mtx_);
    // A run start landed after this check was picked up: q may be the run before's.
    // It armed its own check.
    if (gen != run_gen_) return false;
    // Queued, not yet drained: its end re-sets the state, and the check stays due.
    if (limits_.state == JointLimitsState::kRecovering) return false;
    set_limits_locked(o);
    checked_gen_ = gen;
  }
  const bool jog = startup_jog_eligible_.exchange(false);
  if (!any_out(o) || !jog || estopped()) return true;
  // Waits for the button. Checked again where the motion is built: build_recovery.
  if (o.cwiseAbs().maxCoeff() > kStartupJogMax) return true;
  queue_recovery(q, true);
  return true;
}

bool Supervisor::build_recovery(Inbound& in, JointVec& q_meas) {
  // The mode settle above can span an e-stop, a trip or a whole outage.
  if (!recovery_allowed()) return false;
  // ONE read, taken now, and nothing if it fails: q_meas still holds whatever the
  // last goal's ticks left there, and the joints a recovery does not move are
  // commanded to stay at the q it is built from.
  JointFeedback fb;
  const bool ok = snap_.load(fb);
  in.goal.trajectory = plan_recovery(ok, fb.q, q_lower_, q_upper_, in.startup);
  if (in.goal.trajectory.points.empty()) return false;
  q_meas = fb.q;
  // What is reported while it runs is the motion that was built, not the one the
  // accept expected.
  std::lock_guard<PiMutex> l(limits_mtx_);
  const JointVec o = limit_overshoot(fb.q, q_lower_, q_upper_);
  recovery_target_ = recovery_target(fb.q, q_lower_, q_upper_);
  for (int i = 0; i < kinova::kNumJoints; ++i) recovery_moving_[i] = joint_out(o, i);
  return true;
}

bool Supervisor::queue_recovery(const JointVec& q, bool startup) {
  {
    std::lock_guard<PiMutex> l(limits_mtx_);
    if (limits_.state != JointLimitsState::kOutOfLimits) return false;
    const JointVec o = limit_overshoot(q, q_lower_, q_upper_);
    recovery_target_ = recovery_target(q, q_lower_, q_upper_);
    for (int i = 0; i < kinova::kNumJoints; ++i) recovery_moving_[i] = joint_out(o, i);
    limits_.state = JointLimitsState::kRecovering;
  }
  Inbound in;
  in.recovery = true;
  in.startup = startup;
  std::lock_guard<PiMutex> l(q_mtx_);
  inbox_.push_back(in);
  return true;
}

void Supervisor::finish_recovery() {
  JointFeedback fb;
  const bool ok = snap_.load(fb);
  std::lock_guard<PiMutex> l(limits_mtx_);
  // A torn read keeps the overshoot from the last check: never a phantom zero posture.
  set_limits_locked(ok ? limit_overshoot(fb.q, q_lower_, q_upper_) : limits_.overshoot);
  ++limits_.recoveries_done;
}

std::optional<std::string> Supervisor::limits_refusal() {
  const JointLimitsStatus s = joint_limits_status();
  // The state can lag a return to idle by a few ms (the check waits for fresh
  // feedback), so the latest measured q is checked too: nothing starts with a joint
  // out, and nothing starts on a read that failed.
  JointFeedback fb;
  bool ok = false;
  for (int tries = 0; tries < 3 && !ok; ++tries) ok = snap_.load(fb);
  std::string why = limits_refusal_message(s, ok, fb.q, q_lower_, q_upper_);
  if (why.empty()) return std::nullopt;
  // Refused on the read alone: let the sampler catch the state up.
  if (s.checked && s.state == JointLimitsState::kWithin) arm_limits_check();
  return why;
}

JointLimitsStatus Supervisor::joint_limits_status() {
  JointFeedback fb;
  bool ok = false;
  for (int tries = 0; tries < 3 && !ok; ++tries) ok = snap_.load(fb);
  std::lock_guard<PiMutex> l(limits_mtx_);
  JointLimitsStatus s = limits_;
  s.checked = ready_.load() && checked_gen_ == run_gen_;
  if (s.state == JointLimitsState::kRecovering) {
    for (int i = 0; i < kinova::kNumJoints; ++i)
      s.to_go[i] = (recovery_moving_[i] && ok) ? std::abs(recovery_target_[i] - fb.q[i]) : 0.0;
    s.message = recovering_message(s.to_go, recovery_moving_);
  }
  return s;
}

// The order is what keeps each answer true. The state says where the arm is only
// for a run whose feedback has been checked: with the link down, or up and not yet
// checked, it is the run before's (or the default kWithin), and "every joint is
// within its limits" would be a claim nobody measured. ready_ is read here, under
// the lock run starts bump run_gen_ under: a reconnect bumps before it sets ready_,
// so ready and equal generations together mean this run, checked.
const char* Supervisor::recover_refusal_locked() const {
  if (!ready_.load()) return "arm not ready";
  if (checked_gen_ != run_gen_) return kNoFeedbackRefusal;
  if (limits_.state == JointLimitsState::kWithin)
    return "nothing to recover: every joint is within its limits";
  if (limits_.state == JointLimitsState::kRecovering) return "a recovery is already running";
  return nullptr;
}

RecoverResult Supervisor::recover_joint_limits() {
  {
    std::lock_guard<PiMutex> l(limits_mtx_);
    if (const char* why = recover_refusal_locked()) return {false, why};
  }
  if (contact_latched()) return {false, kContactRefusal};
  if (estopped()) return {false, "e-stop engaged"};
  JointFeedback fb;
  if (!snap_.load(fb)) return {false, "no feedback this instant; try again"};
  if (!queue_recovery(fb.q, false)) {
    // The state moved since the look above (a check, another caller, a drop): say
    // why as it stands now, not that the joints are within.
    std::lock_guard<PiMutex> l(limits_mtx_);
    const char* why = recover_refusal_locked();
    return {false, why ? why : "the arm state changed; try again"};
  }
  std::array<bool, kinova::kNumJoints> moving;
  {
    std::lock_guard<PiMutex> l(limits_mtx_);
    moving = recovery_moving_;
  }
  std::string joints;
  int n = 0;
  for (int i = 0; i < kinova::kNumJoints; ++i) {
    if (!moving[i]) continue;
    joints += (n++ ? ", " : "") + std::to_string(i + 1);
  }
  return {true, n == 1 ? "moving joint " + joints + " back inside its limits"
                       : "moving joints " + joints + " back inside their limits"};
}

}  // namespace kinova::interface
