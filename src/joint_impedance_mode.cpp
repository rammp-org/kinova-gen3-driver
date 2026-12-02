#include "kinova_lowlevel/joint_impedance_mode.h"

#include <algorithm>
#include <cmath>

#include "kinova_lowlevel/units.h"
namespace kinova {

JointImpedanceMode::JointImpedanceMode(Dynamics& dyn, JointImpedanceParams p)
    : dyn_(dyn), ik_(dyn, p.ik) {
  // Cache the URDF limits once. set_gains runs on a non-RT thread and must never
  // touch Dynamics -- it is not thread-safe against the RT loop's fk/jacobian.
  dyn.joint_limits(q_lower_urdf_, q_upper_urdf_);
  dyn.velocity_limits(v_max_urdf_);
  for (int i = 0; i < kNumJoints; ++i) {
    continuous_[i] = !std::isfinite(q_lower_urdf_[i]) && !std::isfinite(q_upper_urdf_[i]);
  }
  seed_limits(p);
  ik_.set_params(p.ik);
  gains_[0] = p;
  gains_[1] = p;
  wd_.arm(p.cmd_timeout_s);
}

void JointImpedanceMode::seed_limits(JointImpedanceParams& p) const noexcept {
  for (int i = 0; i < kNumJoints; ++i) {
    if (!std::isfinite(p.ik.q_lower[i])) p.ik.q_lower[i] = q_lower_urdf_[i];
    if (!std::isfinite(p.ik.q_upper[i])) p.ik.q_upper[i] = q_upper_urdf_[i];
    if (!std::isfinite(p.max_ref_speed[i])) p.max_ref_speed[i] = v_max_urdf_[i];
  }
}

ActuatorModes JointImpedanceMode::required_modes() const {
  ActuatorModes modes;
  modes.fill(ActuatorMode::kTorque);
  return modes;
}

JointImpedanceParams JointImpedanceMode::params() const noexcept {
  return gains_[gains_active_.load(std::memory_order_acquire)];  // copy active slot
}

void JointImpedanceMode::set_gains(const JointImpedanceParams& p) noexcept {
  const int next = 1 - gains_active_.load(std::memory_order_relaxed);
  gains_[next] = p;
  seed_limits(gains_[next]);
  gains_active_.store(next, std::memory_order_release);
}

void JointImpedanceMode::set_target(const Pose& x_d) noexcept {
  const int next = 1 - ext_active_.load(std::memory_order_relaxed);
  ext_target_[next] = x_d;
  ext_active_.store(next, std::memory_order_release);
  source_.store(TargetSource::kPose, std::memory_order_release);
  wd_.bump();  // BOTH setters must bump, or a streamed pose reads as stale
}

void JointImpedanceMode::hold_reference() noexcept {
  source_.store(TargetSource::kEntryHold, std::memory_order_release);
  wd_.bump();
}

void JointImpedanceMode::set_joint_target(const JointTarget& t) noexcept {
  const int next = 1 - jt_active_.load(std::memory_order_relaxed);
  ext_q_target_[next] = t;
  jt_active_.store(next, std::memory_order_release);
  source_.store(TargetSource::kJoint, std::memory_order_release);
  wd_.bump();  // BOTH setters must bump, or a streamed pose reads as stale
}

// s >= 0 arms with s; s < 0 restores this mode's own configured default.
void JointImpedanceMode::set_command_timeout(double s) noexcept {
  wd_.arm(s >= 0.0 ? s : params().cmd_timeout_s);
}

void JointImpedanceMode::on_enter(const JointFeedback& fb) {
  // Hold the measured joint configuration until an external target arrives.
  // Re-seeding from fb.q every cycle would erase the restoring spring error.
  q_d_ = fb.q;
  source_.store(TargetSource::kEntryHold, std::memory_order_release);
  ramp_elapsed_ = 0.0;
  last_ik_ = IkResult{};
  wd_.reset();
  frozen_ = false;
}

void JointImpedanceMode::compute(const JointFeedback& fb, double dt_s, JointCommand& out) {
  const JointImpedanceParams p = params();  // own a snapshot for the whole cycle
  const double speed = speed_scale_.load(std::memory_order_relaxed);  // global scale (#114)

  // Staleness: the stream stopped, so stop chasing it. Freeze the reference at
  // the MEASURED configuration -- the spring error collapses to zero and the arm
  // settles into gravity-comp hold rather than pulling toward a setpoint nobody
  // is maintaining. Done BEFORE q_prev is captured so the freeze lands this
  // cycle instead of being slewed in by the rate limiter below.
  //
  // The freeze LATCHES in RT-owned state and is released only by a fresh
  // command. It deliberately does NOT touch source_: that field names which
  // target buffer to read, every writer of it also writes the buffer it names,
  // and steering it from here would name a buffer no setter had filled. Concretely
  // -- stream poses only, go stale, then close the session: set_command_timeout
  // disarms the watchdog, staleness stops being reported, and the next cycle
  // would resolve a kJoint target out of ext_q_target_, which set_target(JointVec)
  // never wrote. That is uninitialised storage flowing through the clamp (NaN
  // survives std::clamp) into out.torque. Latching instead keeps the freeze in
  // force until a real command arrives, which is also the honest reading of
  // "frozen": disarming the watchdog is not a command and must not un-freeze.
  const bool stale = wd_.tick(dt_s);
  if (wd_.fresh()) frozen_ = false;  // only a fresh command releases the freeze
  if (stale) {
    frozen_ = true;
    q_d_ = fb.q;
    last_ik_ = IkResult{};
  }

  const TargetSource src = source_.load(std::memory_order_acquire);
  const JointVec q_prev = q_d_;

  // Feedforward is used only when the active target actually carries a profile,
  // so the pose/teleop/entry-hold paths keep their previous behaviour exactly —
  // and never while the staleness freeze is latched (the hold must not be
  // fought by a damper chasing a profile nobody is maintaining).
  bool ff_velocity = false, ff_acceleration = false;
  JointVec qd_cmd = JointVec::Zero();
  JointVec qdd_ff = JointVec::Zero();

  if (frozen_) {
    // Frozen: q_d_ already holds fb.q. Resolving a target here would overwrite it.
  } else if (src == TargetSource::kJoint) {
    // Direct joint reference: command it straight through, IK bypassed. The rate
    // limit below still ramps a teleported target in from q_prev, so a distant
    // joint command is not slammed at the arm.
    const JointTarget& t = ext_q_target_[jt_active_.load(std::memory_order_acquire)];
    q_d_ = t.q;
    ff_velocity = t.has_velocity;
    if (ff_velocity) qd_cmd = t.qd;
    ff_acceleration = t.has_velocity && t.has_acceleration;
    if (ff_acceleration) qdd_ff = t.qdd;
    last_ik_ = IkResult{};
  } else if (src == TargetSource::kPose) {
    const Pose target = ext_target_[ext_active_.load(std::memory_order_acquire)];
    ik_.set_params(p.ik);                // fixed-size copy, no alloc
    last_ik_ = ik_.solve(target, q_d_);  // warm-started from last cycle
  } else {
    // No external target: keep the current joint reference. IK
    // would move the redundant posture even with zero Cartesian error, including
    // during the supervisor's settle interval before its first joint target.
    // Leave the non-RT target buffers untouched.
    last_ik_ = IkResult{};
  }

  // Bound reference speed so a teleported target ramps in instead of slamming.
  // The step is folded for continuous joints: a trajectory target arrives in
  // the PLANNER'S convention and can sit on the far branch of the wrap from
  // the (-pi, pi]-wrapped reference (home's j3 = pi lands exactly on the
  // boundary). The raw difference then reads ~2*pi and the reference marches a
  // full turn at max_ref_speed -- on the arm, the joint visibly spinning the
  // long way round until the divergence guard aborts the goal.
  for (int i = 0; i < kNumJoints; ++i) {
    const double max_step = speed * p.max_ref_speed[i] * dt_s;
    double step = q_d_[i] - q_prev[i];
    if (continuous_[i]) step = wrap_to_pi(step);
    q_d_[i] = q_prev[i] + std::clamp(step, -max_step, max_step);
  }

  // The COMMANDED rate, not per-cycle reference deltas. Targets can arrive
  // slower than compute runs (the sampler paces with sleep_for and jitters):
  // a delta-derived rate is N*qd on the cycle after a write and zero on the
  // other N-1, so the damper chatters at the beat frequency instead of
  // damping toward the commanded rate (review finding). The max_ref_speed
  // clamp keeps the feedforward honest against the rate limiter above: never
  // feed forward a motion faster than the reference is allowed to make.
  if (ff_velocity) {
    for (int i = 0; i < kNumJoints; ++i)
      qd_ref_[i] = std::clamp(qd_cmd[i], -speed * p.max_ref_speed[i], speed * p.max_ref_speed[i]);
  } else {
    qd_ref_.setZero();
  }

  // Keep the reference in the SAME representation as the measured angle, which
  // the transport wraps to (-pi, pi]. The rate limit above folds its step, so
  // the reference only ever moves max_step from its wrapped predecessor; this
  // re-wrap is the fold-back at the boundary. Kinematically a no-op --
  // Dynamics packs continuous joints as (cos, sin).
  for (int i = 0; i < kNumJoints; ++i)
    if (continuous_[i]) q_d_[i] = wrap_to_pi(q_d_[i]);

  dyn_.gravity(fb.q, g_);
  dyn_.mass_matrix(fb.q, M_);

  // Leash the SPRING only. Gravity is never scaled or leashed, so the arm cannot
  // sag when the spring saturates. Applied to the torque, not to q_d_ -- pushing
  // the arm away must not corrupt the IK reference.
  for (int i = 0; i < kNumJoints; ++i) {
    // Continuous joints must take the SHORT way round. Both the reference and the
    // measurement live in (-pi, pi], so when they straddle the wrap the raw
    // difference reads ~2*pi instead of ~0; the leash then pins the spring at
    // Kq*leash in a fixed direction and the joint drives around continuously.
    double err = q_d_[i] - fb.q[i];
    if (continuous_[i]) err = wrap_to_pi(err);
    const double e = std::clamp(err, -p.max_tracking_error, p.max_tracking_error);
    // Damping derived from the CURRENT effective inertia, so the damping ratio
    // stays put as the arm changes configuration and as Kq is retuned live.
    // M_(i,i) is the inertia at joint i with the others locked — the right scalar
    // for a decoupled per-joint spring-damper. max(0,...) guards the sqrt against
    // a non-PD mass matrix from a malformed URDF.
    Dq_last_[i] = 2.0 * p.zeta * std::sqrt(std::max(0.0, p.Kq[i] * M_(i, i)));
    // Damp the velocity ERROR, not the velocity. Without qd_ref_ the damper
    // pulls against the arm precisely because it is moving as commanded, which
    // costs a standing lag of 2*zeta*qd*sqrt(M/Kq) — ~0.085 rad per rad/s at
    // joint 1 elbow-up. qd_ref_ is zero unless the target carried a profile, so
    // the teleop/pose paths are unchanged.
    tau_[i] = p.Kq[i] * e - Dq_last_[i] * (fb.qd[i] - qd_ref_[i]);
  }

  // Inertial feedforward: the torque the planned acceleration needs, so the
  // spring is not left to generate it out of tracking error. Only when the
  // planner supplied qdd — M_ is already computed above, so this is one matvec.
  if (ff_acceleration) tau_.noalias() += M_ * qdd_ff;

  // Ramp scales the spring 0->1 over gain_ramp_s on entry; gravity is ALWAYS
  // applied in full so the arm never sags while the spring fades in. ramp uses
  // elapsed-at-start-of-cycle, then advances.
  const double ramp = (p.gain_ramp_s <= 0.0) ? 1.0 : std::min(1.0, ramp_elapsed_ / p.gain_ramp_s);
  tau_ = g_ + ramp * tau_;
  ramp_elapsed_ += dt_s;

  for (int i = 0; i < kNumJoints; ++i)
    tau_[i] = std::clamp(tau_[i], -p.torque_limit[i], p.torque_limit[i]);

  out.mode = ActuatorMode::kTorque;
  out.torque = tau_;
  out.position = fb.q;  // passthrough for following-error hold
}

}  // namespace kinova
