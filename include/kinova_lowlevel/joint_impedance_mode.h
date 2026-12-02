#pragma once
#include <array>
#include <atomic>

#include "kinova_lowlevel/command_watchdog.h"
#include "kinova_lowlevel/control_mode.h"
#include "kinova_lowlevel/diff_ik.h"
#include "kinova_lowlevel/dynamics.h"
#include "kinova_lowlevel/joint_target_sink.h"
#include "kinova_lowlevel/pose_target_sink.h"
namespace kinova {

struct JointImpedanceParams {
  JointVec Kq = (JointVec() << 80, 80, 80, 80, 30, 30, 30).finished();  // N·m/rad
  // Damping is DERIVED, never dialed in:  Dq_i = 2·zeta·sqrt(Kq_i · M_ii(q)).
  // A flat damping vector cannot be right at more than one configuration — on
  // this arm the effective inertia at joint 1 swings ~38x between extended
  // (0.015 kg·m²) and elbow-up (0.573), so any constant is far too high at one end
  // and too low at the other. Deriving it also means retuning Kq never leaves the
  // damping stale.
  // Steady-state lag while tracking is  lag = 2·zeta·qdot·sqrt(M/Kq)  once gravity
  // is compensated — it scales LINEARLY with zeta but only as 1/sqrt(Kq). So zeta
  // is the cheap lever against a "mushy, doesn't match my hand" feel; drop it
  // before reaching for more stiffness.
  double zeta = 0.5;  // damping ratio; 1.0 = critically damped
  // Per-joint ceiling. The URDF gives joints 5-7 an effort limit of 9 N·m; the
  // single scalar CartesianImpedanceParams uses would overrun the wrist by 4x
  // under stiff joint gains.
  JointVec torque_limit = (JointVec() << 39, 39, 39, 39, 9, 9, 9).finished();
  // Spring leash: caps |q_ref - q| per joint so spring torque saturates at
  // Kq*leash while gravity compensation still passes through in full. The total
  // torque clamp cannot do this -- it eats the gravity term under load and the
  // arm sags.
  double max_tracking_error = 0.35;  // rad
  // Per-joint cap on reference motion [rad/s]. Left non-finite it is seeded from
  // the URDF velocity limits, so the cap can never silently sit below what the
  // hardware can actually do — a cap under hand speed accumulates lag that only
  // unwinds when the operator slows down, which reads as mush.
  JointVec max_ref_speed = JointVec::Constant(std::numeric_limits<double>::infinity());
  double gain_ramp_s = 0.1;  // fade the spring in over this window on entry
  // Staleness watchdog for streamed targets. 0 DISABLES it, which is the default
  // and preserves the behaviour every existing caller relies on.
  double cmd_timeout_s = 0.0;
  DiffIkParams ik{};
};

// Joint-space impedance; hold measured joints on entry until a target arrives.
// Explicit Cartesian targets are driven by in-loop IK:
//   q_d  <- DiffIk(target, warm start q_d)          (all 7 joints commanded)
//   tau   = g(q) + ramp * ( Kq∘clamp(q_d-q, ±leash) - Dq∘qd )
// Unlike CartesianImpedanceMode this leaves no uncommanded DOF: the redundant
// joint is resolved inside the IK by posture bias + limit avoidance, so the arm
// cannot drift into an arbitrary configuration.
//
// Tradeoff: end-effector stiffness becomes J^-T Kq J^-1 -- configuration
// dependent and not diagonal in the task frame. For teleop, predictable posture
// is worth more than an exactly shaped task-space ellipsoid.
//
// Live setters publish via a single-writer (non-RT) double-buffer; compute()
// (RT thread) reads one snapshot per cycle.
class JointImpedanceMode : public ControlMode, public PoseTargetSink, public JointTargetSink {
 public:
  JointImpedanceMode(Dynamics& dyn, JointImpedanceParams p = {});
  ActuatorModes required_modes() const override;
  void on_enter(const JointFeedback& fb) override;
  void compute(const JointFeedback& fb, double dt_s, JointCommand& out) override;
  void on_exit() override {}

  // Non-RT setters (call from one supervisor thread).
  void set_gains(const JointImpedanceParams& p) noexcept;
  // Cartesian target: resolved to a joint reference by in-loop IK (PoseTargetSink).
  void set_target(const Pose& x_d) noexcept override;
  // Direct joint reference: commands q_d straight through, bypassing IK
  // (JointTargetSink). This is how the joint-space trajectory executor drives the
  // mode — cuRobo already planned in joint space, so re-solving IK would be a
  // lossy round-trip that could land on a different branch. Latest setter wins:
  // a joint target supersedes any pose target and vice-versa.
  //
  // A target carrying qd/qdd additionally enables feedforward (see compute()).
  void set_joint_target(const JointTarget& t) noexcept override;
  // set_target(const Pose&) above would otherwise hide the position-only
  // set_target(const JointVec&) the sink provides for callers with no profile.
  using JointTargetSink::set_target;

  // Re-arm the staleness watchdog. s >= 0 arms with s; s < 0 restores this
  // mode's own configured default (params().cmd_timeout_s).
  void set_command_timeout(double s) noexcept;

  // Global speed scale (#114), in [0, 1]. The reference rate cap AND the velocity
  // feedforward clamp become speed_scale * max_ref_speed. Set by the Supervisor's sampler
  // every tick (any one non-RT thread), loaded once per compute(). An atomic,
  // not a params field: set_gains replaces the whole parameter set at every
  // impedance goal and stream open, and its double buffer is single-writer.
  void set_speed_scale(double s) noexcept { speed_scale_.store(s, std::memory_order_relaxed); }
  double speed_scale() const noexcept { return speed_scale_.load(std::memory_order_relaxed); }

  // Hold the reference this mode is commanding NOW, whatever target was last
  // written. Safe from any non-RT thread: it only publishes the request, and
  // compute() resolves it against the reference the RT thread owns. The spring
  // stays loaded toward that reference (it is NOT relaxed to the measured
  // joints, which is what a joint target at measured q does), and the velocity
  // and inertial feedforward drop to zero. A request made before on_enter is
  // discarded by on_enter.
  void hold_reference() noexcept;

  // RT-thread-owned state, for tests and post-stop inspection. NOT synchronized:
  // do not call these from another thread while the RT loop is running.
  JointVec reference() const noexcept { return q_d_; }
  IkResult last_ik() const noexcept { return last_ik_; }
  // The damping actually applied last cycle, 2·zeta·sqrt(Kq·M_ii(q)). Worth
  // watching while tuning — it is configuration dependent, so it changes as the
  // arm moves even at a fixed Kq.
  JointVec last_damping() const noexcept { return Dq_last_; }
  // The reference velocity used as feedforward last cycle (zero unless the
  // active target carried a profile). Worth watching while tuning tracking.
  JointVec last_ref_velocity() const noexcept { return qd_ref_; }

  // Snapshot of the live parameter set (RT-safe copy). For tests, diagnostics
  // and gain read-back -- the one way to see what tuning is actually in force.
  JointImpedanceParams params() const noexcept;

 private:
  // Fills any non-finite IK limit with the URDF value cached at construction, so
  // a caller-supplied tighter software limit survives but the default does not
  // leave the solver unbounded.
  void seed_limits(JointImpedanceParams& p) const noexcept;

  Dynamics& dyn_;
  DiffIkSolver ik_;
  JointVec q_lower_urdf_ = JointVec::Zero();  // cached in ctor: set_gains must not
  JointVec q_upper_urdf_ = JointVec::Zero();  // touch Dynamics off the RT thread
  JointVec v_max_urdf_ = JointVec::Zero();    // URDF velocity limits, cached in ctor
  // Which joints are continuous (both URDF limits infinite). The transport wraps
  // every measured angle to (-pi, pi], so on these joints the raw reference-minus-
  // measured difference can be wrong by 2*pi and MUST be wrapped -- see compute().
  std::array<bool, kNumJoints> continuous_{};

  // Gains double-buffer (writer: set_gains; reader: compute). Seeded at ctor.
  JointImpedanceParams gains_[2];
  std::atomic<int> gains_active_{0};

  // Target source, selected by the most recent setter. The setters are
  // single-writer (non-RT); hold_reference() is only an atomic store plus the
  // watchdog bump, and may be called from any non-RT thread.
  //   kEntryHold - keep the current joint reference: the configuration captured
  //                at on_enter until a target arrives, or, after hold_reference(),
  //                the reference being commanded at that moment
  //   kPose      - external Cartesian target -> in-loop IK -> q_d
  //   kJoint     - external joint reference commanded directly (IK bypassed)
  // The RT reader loads source_ once per cycle and reads the matching buffer.
  // Each buffer keeps the same double-buffer + release-store discipline as
  // CartesianImpedanceMode, so the RT reader never observes a torn target.
  enum class TargetSource : int { kEntryHold, kPose, kJoint };
  Pose ext_target_[2];
  std::atomic<int> ext_active_{0};
  JointTarget ext_q_target_[2];
  std::atomic<int> jt_active_{0};
  std::atomic<TargetSource> source_{TargetSource::kEntryHold};

  // Staleness detection for the streamed target -- shared by BOTH setters, so a
  // streamed pose keeps it just as fresh as a streamed joint reference. The
  // RESPONSE -- freezing the reference at measured q -- is this mode's contract
  // and lives in compute().
  CommandWatchdog wd_;
  // Global speed scale (#114). Lock-free for the same reason as the watchdog's
  // timeout: compute() loads it on the RT thread.
  std::atomic<double> speed_scale_{1.0};

  // RT-owned. True once the watchdog has reported staleness, cleared only by a
  // fresh command (or on_enter). Latched rather than recomputed per cycle so that
  // DISARMING the watchdog cannot un-freeze the reference and resurrect a target
  // nobody is maintaining -- see compute().
  bool frozen_ = false;

  JointVec q_d_ = JointVec::Zero();  // integrated reference configuration
  IkResult last_ik_{};
  double ramp_elapsed_ = 0.0;

  JointVec Dq_last_ = JointVec::Zero();  // damping applied last cycle (derived)
  JointVec qd_ref_ = JointVec::Zero();   // reference velocity fed forward last cycle

  // Preallocated RT scratch.
  JointMat M_ = JointMat::Zero();
  JointVec g_ = JointVec::Zero();
  JointVec tau_ = JointVec::Zero();
};

}  // namespace kinova
