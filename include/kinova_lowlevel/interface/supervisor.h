#pragma once
#include <array>
#include <atomic>
#include <chrono>
#include <deque>
#include <functional>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <thread>

#include "kinova_lowlevel/arm_link.h"
#include "kinova_lowlevel/contact_monitor.h"
#include "kinova_lowlevel/dynamics.h"
#include "kinova_lowlevel/feedback_tap.h"
#include "kinova_lowlevel/gripper_controller.h"
#include "kinova_lowlevel/interface/contact.h"
#include "kinova_lowlevel/interface/gains.h"
#include "kinova_lowlevel/interface/joint_limits.h"
#include "kinova_lowlevel/interface/ports.h"
#include "kinova_lowlevel/interface/streaming_session.h"
#include "kinova_lowlevel/interface/trajectory_executor.h"
#include "kinova_lowlevel/joint_impedance_mode.h"
#include "kinova_lowlevel/joint_position_mode.h"
#include "kinova_lowlevel/joint_target_sink.h"
#include "kinova_lowlevel/joint_torque_mode.h"
#include "kinova_lowlevel/joint_velocity_mode.h"
#include "kinova_lowlevel/pi_mutex.h"
#include "kinova_lowlevel/rt_executor.h"
#include "kinova_lowlevel/velocity_reference.h"
namespace kinova::interface {

// Reuse the last-good measured q when a lock-free feedback-snapshot read fails
// (Seqlock::load == false — e.g. the RT writer preempted mid-store). A failed read
// must NEVER inject a bogus q into the divergence guard: on the real arm that
// produced a false PATH_TOLERANCE_VIOLATED abort mid-motion. Mirrors the proven
// last-good-q pattern in apps/trajectory_run.cpp.
inline kinova::JointVec sampled_q(bool loaded, const kinova::JointVec& fresh,
                                  const kinova::JointVec& last) {
  return loaded ? fresh : last;
}

struct SupervisorConfig {
  // Match the 1 kHz RT loop: at 250 Hz each target was held ~4 ms and the rate
  // limiter turned a smooth plan into a staircase. The constructor throws
  // unless 0 < sampler_hz <= kMaxSamplerHz: at SCHED_FIFO a period that rounds
  // to zero would spin and starve every normal thread on its core.
  double sampler_hz = 1000.0;
  double pump_hz = 100.0;
  double mode_settle_s = 0.25;
  // SCHED_FIFO priority for the sampler thread; 0 leaves it a normal thread.
  // It hands the modes one target per tick, so every tick it loses to other
  // load is a target held too long: the modes' rate limiter brakes the arm,
  // then lets it catch up, and a planned motion looks rough. As a normal
  // thread on a loaded host it waited about 100 ms of every second. Keep it
  // far below the RT loop, the UDP receive thread and the NIC IRQ threads; it
  // only has to outrank ordinary load. Best effort, like RtConfig::priority.
  // When raised, start() also: takes the RT loop's core (RtConfig::cpu) out of
  // its affinity, sets SCHED_RESET_ON_FORK so threads a backend callback
  // starts from it come up normal, and every Supervisor lock it shares with
  // other threads is a PiMutex. Last in the struct so positional initialisers
  // written before it existed keep their meaning.
  int sampler_priority = 5;
};
inline constexpr double kMaxSamplerHz = 10000.0;

// Everything the Supervisor needs, in one named place.
//
// POINTERS here, references everywhere else -- which is this library's existing rule, not
// an exception to it. Every stored dependency in include/kinova_lowlevel/ is a reference;
// the one raw pointer is RtExecutor's requested_ mode, and it is a pointer because a mode
// may be absent or swapped. A reference means "always there"; a pointer means "may be
// absent."
//
// The pointers exist ONLY at this construction boundary, so fields can be named and
// defaulted -- a struct of references would force positional initialisation and would
// still fail to compile at every site when a member is added, which is the breakage being
// replaced. require() converts each one to a reference immediately, so what the Supervisor
// STORES matches every other unit and the pointer-ness never leaks past the constructor.
//
// The cost is a null check, paid once in a constructor that throws naming the field. This
// repo fails loud at startup rather than degrading at 1 kHz.
//
// Assign by name at the call site:
//     SupervisorDeps d;
//     d.pos = &pos; d.imp = &imp; ... d.stream = &backend; d.action = &router;
//     Supervisor sup{d};
// which is legible in a way that ten positional arguments -- two of which were the same
// object passed as different port types -- was not.
struct SupervisorDeps {
  JointPositionMode* pos = nullptr;
  JointImpedanceMode* imp = nullptr;
  JointTorqueMode* tau = nullptr;
  JointVelocityMode* vel = nullptr;
  RtExecutor* exec = nullptr;
  Seqlock<JointFeedback>* snap = nullptr;
  Dynamics* pump_dyn = nullptr;
  StreamPort* stream = nullptr;
  ActionServerPort* action = nullptr;
  // OPTIONAL. Null means this robot has no gripper, which is a real configuration --
  // GripperFeedback::present exists for exactly that. Gripper commands become no-ops
  // and on_query_gripper reports present=false. Not validated by require().
  GripperController* grip = nullptr;
  // OPTIONAL. Null means contact detection is off: on_set_contact_thresholds
  // refuses and on_query_contact reports enabled = false. When set, the
  // constructor throws unless validate_profiles(contact_profiles) passes and
  // contact_profiles.ceiling equals contact->ceiling(), and then applies the
  // kDefault profile (contact_profiles.normal). The executor must have the same
  // monitor attached (RtExecutor::attach_contact).
  ContactMonitor* contact = nullptr;
  ContactProfiles contact_profiles{};
  SupervisorConfig cfg{};
};

class Supervisor : public CommandSink,
                   public StreamSink,
                   public GripperSink,
                   public kinova::LinkListener {
 public:
  explicit Supervisor(const SupervisorDeps& deps);
  ~Supervisor();
  void start();  // request initial (position) mode; spawn sampler + pump threads
  void stop();   // signal + join both threads

  // CommandSink (called on the backend thread):
  GoalResponse on_trajectory_goal(const TrajectoryGoal&) override;
  void on_trajectory_accepted(const GoalId&, const TrajectoryGoal&) override;
  CancelResponse on_trajectory_cancel(const CancelRequest&) override;
  GainsResult on_set_gains(const GainsRequest&) override;
  SpeedResult on_set_speed_override(const SpeedOverrideRequest&) override;
  ArmState on_query_state() override;
  void on_halt(HaltReason) override;
  // Validated against the ceiling, then handed to the monitor (adopted within one
  // RT cycle). Works while latched. Refused without a monitor.
  ContactThresholdsResult on_set_contact_thresholds(const ContactThresholdsRequest&) override;
  ContactState on_query_contact() override;

  // Clear a contact latch (any thread; /clear_faults). Returns true if a latch was
  // set. Then: halts with kContact (a no-op repeat unless the sampler has not seen
  // this latch yet), requests position mode, whose on_enter holds at the measured q
  // once the executor leaves float, and then asks the monitor to clear. Returns
  // false, and does nothing, when nothing is latched or there is no monitor.
  bool clear_contact();

  // StreamSink (called on the backend thread):
  StreamOpenResult on_stream_open(const StreamOpenRequest&) override;
  void on_stream_close(const StreamCloseRequest&) override;
  void on_setpoint_joint_position(const JointSetpoint&) override;
  void on_setpoint_joint_velocity(const JointSetpoint&) override;
  void on_setpoint_joint_torque(const JointSetpoint&) override;
  void on_setpoint_pose(const PoseSetpoint&) override;
  void on_setpoint_twist(const TwistSetpoint&) override;
  StreamStatus on_query_stream() override;

  // LinkListener (called on ArmLink's thread). Not kRunning: halt everything,
  // refuse goals and streams, and have the next executor run adopt position mode
  // seeded from fresh feedback. kRunning: accept work again. A Supervisor that
  // is never told (no ArmLink) stays ready, as before.
  void on_link_state(kinova::LinkState s) override;
  bool arm_ready() const { return ready_.load(); }

  // GripperSink (called on the backend thread):
  void on_gripper_setpoint(const GripperSetpoint&) override;
  GripperState on_query_gripper() override;

  // Global speed scale (#114): one number that scales every arm motion --
  // trajectories, joint velocity and twist streams (stiff and compliant), and
  // joint position streams. Not joint torque streams, not the gripper. Anyone
  // may raise or lower it (no token, e-stop or not). Refused, not clamped,
  // outside [kMinSpeedScale, 1.0]. Any thread.
  SpeedResult set_speed_override(double s);
  // The TARGET the last accepted set asked for.
  double speed_override() const { return speed_override_.load(); }
  // The value actually in force: speed_override() slewed at kScaleSlewPerSec by
  // the sampler, which hands this one value to every consumer each tick.
  double applied_speed_scale() const { return speed_applied_.load(); }

  // Joint limits (design 2026-11-28-arm-fault-recovery). Measured q is checked against
  // the URDF limits at every run start (start(), on_link_state(kRunning)), after a
  // contact clear and at every return to the idle hold. A joint more than kLimitTolerance past
  // a limit puts the Supervisor out of limits: goals and stream opens are refused,
  // naming the joint, until recover_joint_limits() has moved it back. Gripper
  // setpoints, e-stop, faults and contact detection are unaffected. At the first
  // connect of the process only, offsets up to kStartupJogMax are recovered without
  // being asked (the startup jog), unless the e-stop is engaged.
  //
  // After start() and after every reconnect, goals, stream opens and recoveries are
  // also refused (kNoFeedbackRefusal) until the check has run on feedback from that
  // run: the snapshot left over from before an outage is not a measurement of where
  // the arm is now. JointLimitsStatus::checked says which side of that it is.
  //
  // A recovery that ends anywhere but where it was sent (blocked, halted, the
  // divergence guard) holds where the arm is; see JointPositionMode::hold_measured.
  //
  // The e-stop latch lives in the Arbiter, upstream of this class. Set before
  // start(); unset means never engaged. bringup: [&arb] { return arb.estopped(); }.
  void set_estop_probe(std::function<bool()> engaged) { estop_probe_ = std::move(engaged); }
  // Any thread. Refused unless out of limits, the link is running, this run's
  // feedback has been checked, no contact stop is latched and the e-stop is not
  // engaged. Accepted: kRecovering at once; the motion is
  // a slow position-mode trajectory of only the offending joints, run by the sampler on
  // the ordinary trajectory path. Its end re-checks the limits and bumps
  // JointLimitsStatus::recoveries_done; a halt of any kind ends it the same way.
  RecoverResult recover_joint_limits();
  // Any thread. While kRecovering, to_go and message come from the latest feedback.
  JointLimitsStatus joint_limits_status();

  // Test/diagnostic: is a streaming session currently admitting setpoints?
  bool stream_is_open() const { return stream_open_.load(); }
  // Why the last session ended. Distinct causes because a client cannot otherwise
  // tell a lapsed deadline (its own fault, retry) from an IK fault (the pose path
  // stopped converging, retrying the same stream reproduces it).
  StreamCloseCause stream_close_cause() const { return close_cause_.load(); }

 private:
  struct Inbound {
    GoalId id;
    TrajectoryGoal goal;
    bool cancel = false;
    // ACCEPTed but overtaken by a halt (or accepted while the arm is down): the
    // sampler settles it kHalted with `why` instead of running it.
    bool halted = false;
    HaltReason why = HaltReason::kOwnershipRevoked;
    // A joint-limit recovery, not a client goal: settled into the limits state,
    // never through action_. The sampler builds its trajectory when it drains it.
    bool recovery = false;
    // A recovery nobody asked for (the startup jog): capped at kStartupJogMax, on
    // the measurement its trajectory is built from.
    bool startup = false;
  };
  void sampler_loop();
  void pump_loop();
  bool contact_latched() const { return contact_ && contact_->latched(); }
  // The joint-target sink a control mode kind owns, EXPLICIT over all four kinds.
  // nullptr for the kinds that have no joint target (kTorque, kVelocity) so a
  // caller must decide what to do rather than silently writing into pos_.
  kinova::JointTargetSink* sink_for(ControlModeKind);
  // The pose-target sink a control mode kind owns, EXPLICIT for the same reason
  // sink_for is: an inline "impedance or else" ternary would recreate the exact
  // binary mapping sink_for's own comment records as having been wrong before.
  kinova::PoseTargetSink* pose_sink_for(ControlModeKind);
  // One teardown, four callers: graceful close, deadline expiry, IK fault, on_halt.
  void close_stream(StreamCloseCause);
  // Resolve a command's ImpedanceGains against the session default and push it into
  // imp_. gains_mtx_ makes the two writer sites (sampler drain, backend stream
  // open) mutually exclusive on imp_.set_gains' single-writer double-buffer --
  // they are already mutually exclusive by the goal/stream gating, but that
  // argument is three files wide; the mutex makes it local. Never on the RT path.
  void apply_impedance_gains(const ImpedanceGains& s);
  // Joint limits; see recover_joint_limits(). Sampler-only unless noted.
  void settle_goal(const GoalId& id, bool recovery, const TrajectoryResult& r);
  // Any thread. run_start: a new executor run, so nothing is admitted until the
  // check has run on its feedback.
  void arm_limits_check(bool run_start = false);
  // q read for the check picked up at run generation `gen`. False: not evaluated (a
  // recovery is queued, or a run start landed since).
  bool check_limits(const JointVec& q, uint64_t gen);
  bool queue_recovery(const JointVec& q, bool startup);  // any thread; false unless kOutOfLimits
  bool limits_checked();                                 // any thread
  // May a recovery start now? Asked again at every step between accept and motion.
  bool recovery_allowed() {
    return ready_.load() && !contact_latched() && !estopped() && limits_checked();
  }
  // Fill in a recovery's trajectory from one fresh read, which becomes q_meas.
  // False: not built, and the recovery must end.
  bool build_recovery(Inbound& in, JointVec& q_meas);
  void finish_recovery();
  // Why recover_joint_limits() is refused on the limits state, or null when a joint
  // is out and this run has measured it. Caller holds limits_mtx_.
  const char* recover_refusal_locked() const;
  void set_limits_locked(const JointVec& overshoot);  // caller holds limits_mtx_
  std::optional<std::string> limits_refusal();        // any thread
  bool estopped() const { return estop_probe_ && estop_probe_(); }

  JointPositionMode& pos_;
  JointImpedanceMode& imp_;
  JointTorqueMode& tau_;
  JointVelocityMode& vel_;
  RtExecutor& exec_;
  Seqlock<JointFeedback>& snap_;
  Dynamics& pump_dyn_;
  StreamPort& stream_;
  ActionServerPort& action_;
  // Pointer, not a reference -- legitimately absent on a robot with no gripper.
  GripperController* grip_ = nullptr;
  // Pointer, not a reference -- absent when contact detection is off.
  ContactMonitor* contact_ = nullptr;
  const ContactProfiles contact_profiles_;
  // Serialises the monitor's single-writer calls (set_thresholds, request_clear)
  // and guards the three fields below. Taken before stream_mtx_ / q_mtx_ (clear_contact
  // halts under it); never taken under either. Never on the RT path.
  PiMutex contact_mtx_;
  ContactProfile contact_profile_ = ContactProfile::kDefault;  // last accepted
  JointVec contact_theta_ = JointVec::Zero();                  // what it resolved to
  ContactStatus contact_status_{};  // last whole status read, for a torn one
  // Set by clear_contact, exchanged by the sampler: resets its latch edge detector.
  std::atomic<bool> contact_cleared_{false};
  SupervisorConfig cfg_;
  // Which joints wrap into (-pi, pi]. Derived from the URDF in the constructor and
  // handed to every TrajectoryExecutor this class builds, so the divergence guard
  // can tell a boundary crossing from a real divergence.
  std::array<bool, kinova::kNumJoints> continuous_{};

  std::optional<TrajectoryExecutor> traj_;  // rebuilt on mode switch
  // Which mode the EXECUTOR is running. ATOMIC because it is written by the
  // sampler on a goal-driven mode change AND by the backend thread when a
  // streaming session opens in a different mode, while both threads read it.
  // It deliberately does NOT say what traj_ is bound to -- see traj_bound_kind_.
  // Merging the two is what let a stream's mode change leave traj_ writing into
  // a mode nobody is running. It is also the ONLY record of the running mode:
  // on_trajectory_goal reads it directly, so there is no second (binary) copy to
  // fall out of step -- a kTorque stream is reported as kTorque, not as position.
  std::atomic<ControlModeKind> active_mode_kind_{ControlModeKind::kPosition};
  // Which mode's sink traj_ is actually bound to. SAMPLER-OWNED: set at every
  // traj_.emplace() and read only by the sampler, so no backend-thread mode
  // change can desynchronise it from traj_. Both must agree with the goal before
  // the rebind may be skipped -- either one alone leaves a silent desync.
  ControlModeKind traj_bound_kind_ = ControlModeKind::kPosition;
  std::atomic<bool> in_flight_{false};  // read by on_trajectory_goal

  // The global speed scale's TARGET. Written by any caller of
  // set_speed_override, read by the sampler. Only ever slows the arm: values
  // outside [kMinSpeedScale, 1.0] are refused, not clamped.
  std::atomic<double> speed_override_{1.0};
  // The slewed value in force. Sampler-written (slew_scale toward
  // speed_override_ once per tick, then pushed into pos_, imp_, vel_ and used
  // by the trajectory executor and the compliant-velocity step); atomic only
  // so it can be read back from other threads.
  std::atomic<double> speed_applied_{1.0};
  static_assert(std::atomic<double>::is_always_lock_free,
                "speed_override_ is read from the sampler thread; must be lock-free");

  // What a bare command (ImpedanceGains{} == kSessionDefault) resolves to.
  // Initially the kMedium profile; replaced whole by on_set_gains. Guarded by
  // gains_mtx_, which also serialises the imp_.set_gains writer sites.
  PiMutex gains_mtx_;
  JointImpedanceParams session_default_params_ = profile_params(GainsProfile::kMedium);

  StreamingSession session_;              // streaming-tier lifecycle
  std::atomic<bool> stream_open_{false};  // mirrors session_, read by the sampler + goal pre-check
  // Why the last session ended. Written by whichever thread ran the teardown,
  // read by anyone asking after the fact.
  std::atomic<StreamCloseCause> close_cause_{StreamCloseCause::kNone};
  // Serialises the streaming WRITES (admit + set_target) against the teardown's
  // hold latch. The mark-closed-first ordering decides WHETHER a setpoint is
  // admitted; this makes admit-and-write atomic with respect to close_stream(),
  // so a setpoint that has already passed admit() can never interleave with the
  // teardown's write into the same single-writer double buffer. It ALSO serialises
  // close_stream() against on_stream_open()'s tail, so a close still in flight
  // cannot disarm the watchdog a re-open has just armed, and serialises the
  // gripper's set_target() against on_halt's release(). Backend/sampler threads
  // only -- never taken on the RT path, and never held across the mode settle.
  PiMutex stream_mtx_;
  JointVec stream_hold_q_ = JointVec::Zero();   // last-good measured q for the teardown hold
  bool have_hold_q_ = false;                    // false until the first successful snapshot read
  std::chrono::steady_clock::time_point t0_{};  // time origin for session stamps; set in start()

  // Compliant velocity/twist sessions (#63). The backend thread only STORES the
  // latest command here (client rates are irregular); the SAMPLER integrates it
  // into a leashed position reference at its own fixed rate and is the ONLY
  // writer of imp_'s joint target while such a session is open -- a direct
  // backend write would put two writers on one single-writer double buffer.
  // All three are guarded by stream_mtx_ (seeded at open, read/advanced by the
  // sampler tick, overwritten by setpoints).
  JointVec stream_q_ref_ = JointVec::Zero();   // integrated reference configuration
  JointVec stream_qd_cmd_ = JointVec::Zero();  // latest joint-velocity command
  kinova::Vector6 stream_twist_cmd_ = kinova::Vector6::Zero();  // latest EE twist command
  kinova::TwistDlsSolver stream_dls_;                           // sampler-only solver scratch
  kinova::TwistDlsParams stream_dls_params_{};  // defaults match JointVelocityParams
  kinova::Jacobian6 sampler_J_;                 // sampler-only, filled under dyn_mtx_
  // URDF joint limits, cached in the constructor (Dynamics is not thread-safe
  // against the RT loop): the sampler's integrate step clamps against them.
  JointVec q_lower_ = JointVec::Zero();
  JointVec q_upper_ = JointVec::Zero();
  JointVec v_max_ = JointVec::Zero();  // URDF velocity ratings: the compliant
                                       // stream cap, same source the stiff
                                       // velocity mode seeds its max_qd from
  // pump_dyn_ is shared: the pump computes fk/jacobian for state publishing,
  // the sampler needs the jacobian for the twist resolution. Both threads are
  // non-RT; this mutex never appears on the RT path. Taken AFTER stream_mtx_
  // when both are held (sampler tick) -- keep that order.
  PiMutex dyn_mtx_;

  kinova::Jacobian6 pump_J_;            // preallocated; pump thread only
  JointVec pump_g_ = JointVec::Zero();  // gravity scratch; pump thread only

  PiMutex q_mtx_;
  std::deque<Inbound> inbox_;                               // backend -> sampler handoff
  bool halt_pending_ = false;                               // guarded by q_mtx_
  HaltReason halt_reason_ = HaltReason::kOwnershipRevoked;  // guarded by q_mtx_
  Seqlock<ArmState> state_snap_;                            // pump -> query_state

  // Written by on_link_state; read by the goal/stream/gripper pre-checks.
  std::atomic<bool> ready_{true};

  // Joint limits. limits_mtx_ is a leaf: nothing else is ever taken under it.
  std::function<bool()> estop_probe_;  // set before start(), read-only after
  PiMutex limits_mtx_;
  JointLimitsStatus limits_;                                // guarded by limits_mtx_
  JointVec recovery_target_ = JointVec::Zero();             // guarded by limits_mtx_
  std::array<bool, kinova::kNumJoints> recovery_moving_{};  // guarded by limits_mtx_
  // A check is due on feedback newer than snapshot version limits_check_after_.
  std::atomic<bool> limits_check_pending_{false};
  uint32_t limits_check_after_ = 0;  // guarded by limits_mtx_
  // Run starts so far, and the one whose feedback the limits were last checked on.
  // Unequal: this run is unchecked. Both guarded by limits_mtx_, so a check that
  // read the previous run's feedback can never mark a newer run checked.
  uint64_t run_gen_ = 1;
  uint64_t checked_gen_ = 0;
  // The startup jog: only the first check of the process, and not once the link has
  // faulted, a contact stop been cleared, or a goal or stream started before it.
  std::atomic<bool> startup_jog_eligible_{true};
  bool active_recovery_ = false;  // sampler-only: the active goal is a recovery

  std::atomic<bool> running_{false};
  std::thread sampler_, pump_;
};
}  // namespace kinova::interface
