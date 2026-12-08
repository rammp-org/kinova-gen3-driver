# Arm Fault Recovery Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** One "Recover arm" action brings the Gen3 back from every recoverable fault: the driver never jumps a joint that is past its limit, refuses ordinary motion until recovered, recovers with a slow trajectory of only the offending joints (unprompted only at first connect for ≤ 0.15 rad), and a recovery engine in kinova-gen3-ros2 drives the button.

**Architecture:** Driver: a per-cycle widened clamp in `JointPositionMode`; pure limit helpers in a new `interface/joint_limits.{h,cpp}`; a `JointLimitsState` machine inside the `Supervisor`, evaluated by the sampler at run start and at every return to idle, whose recovery is an internal trajectory goal on the existing drain → mode switch → `TrajectoryExecutor` path. ROS: a `/recover_joint_limits` Trigger and a `Joint limits` diagnostics task in the C++ node, and a new Python `kinova_gen3_recovery` package that registers with the orchestrator as a system engine.

**Tech Stack:** C++17, gtest, Pinocchio (driver); ROS 2 Humble rclcpp + rclpy, pytest (ros2 repo).

**Spec:** `docs/superpowers/specs/2026-11-28-arm-fault-recovery-design.md` (approved 2026-11-28). Tracks rammp-org/rammp-deployments#147; supersedes driver#116/#87; depends on rammp-org/rammp-orchestrator#9.

## Global Constraints

- Nothing added to `compute()` or the executor cycle may allocate, lock or block. `rt_safety_test` stays green.
- Benchmark before/after the clamp change (`--csv`, p50/p99/p99.9/max, overruns) and record it in the driver PR.
- No change to `GoalResponse`, result codes or any `CommandSink`/`StreamSink` signature (December API freeze; 1.4.0 allows a service + diagnostics task only).
- Limits are `Dynamics::joint_limits()` (the Supervisor's cached `q_lower_`/`q_upper_`).
- Builder's values: tolerance `0.01` rad, recovery margin `0.05` rad, recovery peak speed `0.1` rad/s, startup jog only when every overshoot ≤ `0.15` rad.
- Refusal text, exact: `joint 4 is 0.104 rad past its lower limit; call /recover_joint_limits` (1-based joint, 3 decimals; several joints joined with `, ` before the single `; call …`).
- Recovering text, exact: `recovering: joint 4, 0.06 rad to go` (2 decimals; several joints joined with `; `).
- Gripper setpoints stay accepted while out of limits. E-stop, arm faults and contact detection behave as today.
- The startup jog: first connect of the process only, never after a fault/clear/reconnect, never while e-stopped.
- Driver builds here sim-only: `$SCRATCH/kb.sh <repo> <build-dir-name> [gtest args]` (wraps `~/kdeps`; see repo CLAUDE.md for the cmake line).
- Git: branch per change, explicit `git add <paths>`, never `.hil.yml`. Draft PRs to `dev`. Never merge/tag/release.

## Review Focus

1. A goal accepted in the ~1 ms between a run start and the first limit check runs with a joint out. Expected: position mode holds the joint (no jump); the goal is not refused. Pinned by the JointPositionMode tests (Task 2); the window is accepted, not closed.
2. An ownership re-grant (`Arbiter::grant` over an existing owner) during a recovery halts it like any halt. Expected: state returns to `out_of_limits`, `recoveries_done` bumps, the button comes back. Test in Task 5 (`HaltDuringRecoveryEndsIt`).
3. A client cancel while the recovery runs. Expected: ignored, the recovery finishes. Test in Task 5 (`CancelDoesNotStopRecovery`).
4. A torn snapshot read when the check is due. Expected: the check stays pending, never evaluates a phantom zero posture. Covered by construction (`snap_.load` gate); reviewer checks it.
5. A recovery that ends with the joint still out (blocked, path tolerance). Expected: `out_of_limits` again with the fresh overshoot, `recoveries_done` bumps. Covered by `HaltDuringRecoveryEndsIt` (same finish path).

---

## Part 1 — kinova-gen3-driver (branch `feat/arm-fault-recovery`, cut from this worktree's HEAD)

### Task 1: Position-mode benchmark (baseline numbers first)

There is no benchmark that runs `JointPositionMode`, so the clamp change cannot be measured without one.

**Files:**
- Create: `apps/benchmark_joint_position.cpp` (copy of `apps/benchmark_joint_impedance.cpp` with `JointPositionMode`/`JointPositionParams`; same flags; `--track` streams the same sinusoid via `set_joint_target`; log prefix `[jpos]`; drop impedance-only flags)
- Modify: `CMakeLists.txt` (an `add_executable(benchmark_joint_position …)` block mirroring `benchmark_joint_impedance`)

- [ ] Step 1: Write the app + CMake block. Build on the branch.
- [ ] Step 2: Copy both into the baseline worktree `$SCRATCH/base` (detached at `c5ceb0d`, local only, never committed), build `build-afr-base`, run three times each: hold and `--track`, `--sim --urdf models/gen3_7dof_2f85.urdf --ee-frame gen3_end_effector_link --rate 1000 --duration 10 --csv $SCRATCH/bench/base-{hold,track}-N.csv`. Record p50/p99/p99.9/max/overruns from the app's summary lines into `$SCRATCH/bench/results.md`.
- [ ] Step 3: Commit: `git add apps/benchmark_joint_position.cpp CMakeLists.txt` — `bench: position-mode benchmark (hold and --track)`.

### Task 2: No-jump clamp in `JointPositionMode`

**Files:**
- Modify: `src/joint_position_mode.cpp` (the per-joint loop, lines ~186-220), `include/kinova_lowlevel/joint_position_mode.h` (class comment: the pipeline line "clamped to the position limits")
- Test: `tests/joint_position_mode_test.cpp`

**Decision (builder's choice "how the widened bounds are carried"): per cycle, from the reference itself.** Before the loop's updates, for each bounded joint `lo = min(p.q_lower[i], q_ref_[i])`, `hi = max(p.q_upper[i], q_ref_[i])` using the reference as it stood at the start of the cycle (after the stale freeze, which sets it to `fb.q`). Both the target clamp and the final guard use `[lo, hi]`. On entry `q_ref_ = fb.q`, so the first bounds include the measured position; afterwards the reference can only stay or move inward, so the bounds shrink monotonically and never widen outward. Within limits `lo == q_lower`, `hi == q_upper`: unchanged. No new members, two `min/max` per joint.

- [ ] Step 1: Failing tests (2f85 URDF via `URDF_PATH`; joint index 3 limits ±2.66; `dt = 0.001`; default params except where noted):
  - `JointPositionMode.PastLimitAtEntryFirstCommandIsMeasured`: fb `q[3] = -2.76`, others 0. `on_enter(fb)`, `compute` once with no target → `out.position[3] == -2.76` (EXPECT_DOUBLE_EQ). 100 more cycles → still `-2.76`.
  - `JointPositionMode.PastLimitNeverMovesOutward`: same entry; `set_target` with `q[3] = -3.0`; 500 cycles, fb held at entry → every cycle `out.position[3] >= -2.76`.
  - `JointPositionMode.PastLimitFollowsTargetStillOutside`: same entry; target `q[3] = -2.70`; per-cycle step ≤ `max_ref_speed[3]*dt + 1e-12`; after 1000 cycles `out.position[3]` within 1e-9 of `-2.70` (not `-2.66`).
  - `JointPositionMode.PastLimitOnceInsideStaysInside`: same entry; target `-2.0` until the reference passes `-2.66`; then target `-2.9` → reference never below `-2.66` again.
  - `JointPositionMode.PastUpperLimitMirror`: fb `q[3] = +2.76`, target `+3.0` → stays `2.76`; target `+2.70` → reaches `2.70`.
- [ ] Step 2: Run `--gtest_filter='JointPositionMode.Past*'` → FAIL (first command `-2.66`).
- [ ] Step 3: Implement the widened bounds as decided above; update the header pipeline comment ("clamped to the position limits, widened to wherever the reference already is: it never moves outward") and the final-guard comment.
- [ ] Step 4: Run `--gtest_filter='JointPositionMode*:RtSafety*'` → PASS, then the whole suite.
- [ ] Step 5: Benchmark after: same 3×2 runs as Task 1 on the branch build (`build-afr`), into `$SCRATCH/bench/after-*.csv`, table in `results.md` (before/after side by side).
- [ ] Step 6: Commit `src/joint_position_mode.cpp include/kinova_lowlevel/joint_position_mode.h tests/joint_position_mode_test.cpp` — `position mode: never jump a joint past its limit (hold, move inward only)`.

### Task 3: Pure limit helpers

**Files:**
- Create: `include/kinova_lowlevel/interface/joint_limits.h`, `src/interface/joint_limits.cpp`, `tests/interface/joint_limits_test.cpp`
- Modify: `CMakeLists.txt` (add the .cpp to the library sources list next to `src/interface/contact.cpp`, the test to `unit_tests`)

**Interfaces (Produces), namespace `kinova::interface`:**
```cpp
inline constexpr double kLimitTolerance = 0.01;  // rad past a limit before a joint counts as out
inline constexpr double kRecoveryMargin = 0.05;  // rad inside the limit a recovery ends at
inline constexpr double kRecoverySpeed = 0.1;    // rad/s, peak joint speed of a recovery
inline constexpr double kStartupJogMax = 0.15;   // rad, largest overshoot the startup jog fixes
inline constexpr double kRecoveryPathTolerance = 0.2;  // rad, divergence guard on the recovery

enum class JointLimitsState { kWithin, kOutOfLimits, kRecovering };
struct JointLimitsStatus {
  JointLimitsState state = JointLimitsState::kWithin;
  JointVec overshoot = JointVec::Zero();  // signed: <0 past lower, >0 past upper; last check
  JointVec to_go = JointVec::Zero();      // kRecovering: |target - q| per moving joint, live
  std::string message;                    // "" when kWithin
  uint64_t recoveries_done = 0;           // bumped once per recovery, after state is re-set
};
struct RecoverResult { bool accepted = false; std::string message; };

// Signed overshoot; 0 inside a limit and on continuous (infinite-limit) joints.
JointVec limit_overshoot(const JointVec& q, const JointVec& lo, const JointVec& hi);
// Any |overshoot| > kLimitTolerance.
bool any_out(const JointVec& overshoot);
// Joint i (0-based) is out: |overshoot[i]| > kLimitTolerance.
bool joint_out(const JointVec& overshoot, int i);
std::string out_of_limits_message(const JointVec& overshoot);  // exact copy: Global Constraints
std::string recovering_message(const JointVec& to_go, const std::array<bool, kNumJoints>& moving);
// Offending joints -> limit -/+ kRecoveryMargin; every other joint -> q.
JointVec recovery_target(const JointVec& q, const JointVec& lo, const JointVec& hi);
// Two waypoints, q at t=0 and recovery_target at t=T, has_velocities with zero qd at
// both ends (cubic Hermite, peak speed 1.5*|d|/T), T = 1.5 * max|d| / kRecoverySpeed.
// Empty Trajectory when nothing is out.
Trajectory recovery_trajectory(const JointVec& q, const JointVec& lo, const JointVec& hi);
```

- [ ] Step 1: Failing tests (`JointLimits.*`), limits `lo/hi` from the 2f85 `Dynamics`:
  - `OvershootSignedAndContinuousZero`: `q[3]=-2.76` → `overshoot[3]` ≈ `-0.10`; `q[1]=2.50` → ≈ `+0.09`; `q[0]=10.0` (continuous) → `0`.
  - `ToleranceDoesNotFlap`: `q[3] = -2.66 - 0.009` → `!any_out`; `-2.66 - 0.011` → `any_out`.
  - `MessageExact`: `q[3]=-2.764` → `"joint 4 is 0.104 rad past its lower limit; call /recover_joint_limits"`; plus `q[1]=2.46` → `"joint 2 is 0.050 rad past its upper limit, joint 4 is 0.104 rad past its lower limit; call /recover_joint_limits"`.
  - `RecoveringMessageExact`: `to_go[3]=0.06`, moving j4 → `"recovering: joint 4, 0.06 rad to go"`.
  - `RecoveryTargetOnlyOffenders`: `q[3]=-2.76`, `q[5]=-2.665` (inside tolerance), others 0.3 → target `[3] == -2.61`, `[5] == q[5]`, all others `== q`.
  - `RecoveryTrajectorySpeedBound`: sample `sample()` every 1 ms over `[0, T]`, max finite-difference speed per joint ≤ `kRecoverySpeed * 1.001`; non-moving joints constant; first point `q`, last point target.
  - `RecoveryTrajectoryEmptyWhenWithin`.
- [ ] Step 2: Run → FAIL (no such header).
- [ ] Step 3: Implement. `snprintf` for the decimals is fine (non-RT).
- [ ] Step 4: Run `--gtest_filter='JointLimits*'` → PASS.
- [ ] Step 5: Commit the five paths — `interface: joint-limit check, refusal text and recovery trajectory helpers`.

### Task 4: Test infrastructure — ideal position servo in `SimTransport`, `Arbiter::estopped()`

**Files:**
- Modify: `include/kinova_lowlevel/sim_transport.h`, `src/sim_transport.cpp`, `include/kinova_lowlevel/interface/arbiter.h`, `tests/sim_transport_test.cpp`, `tests/interface/arbiter_test.cpp`

**Interfaces (Produces):**
- `void SimTransport::set_position_tracking(bool on)` (an `std::atomic<bool>`, default false). When on and `cmd.mode == ActuatorMode::kPosition`, `exchange`/`send` set `state_.q = cmd.position` before reporting. Off: behaviour unchanged.
- `bool Arbiter::estopped() const noexcept` — `estopped_.load(acquire)`, no lock (safe to call from the Supervisor's sampler while a delegated call holds `m_`).

- [ ] Step 1: Failing tests: `SimTransport.PositionTrackingFollowsCommand` (on: feedback q equals the last kPosition command; off: unchanged; a kTorque command never moves q); `Arbiter.EstoppedAccessorLockFree` (false, `estop()` → true, `estop_clear()` → false).
- [ ] Step 2: Run → FAIL. Step 3: Implement. Step 4: Run → PASS.
- [ ] Step 5: Commit — `sim: optional ideal position servo; arbiter: lock-free estopped()`.

### Task 5: Supervisor out-of-limits state, refusals and `recover_joint_limits()`

**Files:**
- Modify: `include/kinova_lowlevel/interface/supervisor.h`, `src/interface/supervisor.cpp`
- Create: `tests/interface/joint_limits_supervisor_test.cpp` (own fixture, a trimmed copy of `SupFix` from `supervisor_test.cpp` with `sim.set_position_tracking(true)` and a `std::atomic<bool> estop{false}` wired through `set_estop_probe`); add to `CMakeLists.txt`

**Interfaces (Produces), public on `Supervisor`:**
```cpp
// Any thread, before start(). Unset: never e-stopped. bringup wires [&arb]{ return arb.estopped(); }.
void set_estop_probe(std::function<bool()> engaged);
// Any thread. Refused (accepted=false) with: "nothing to recover: every joint is within its limits"
// (kWithin), "a recovery is already running" (kRecovering), "arm not ready" (!ready_),
// kContactRefusal (latched), "e-stop engaged" (probe). Accepted: state -> kRecovering at once,
// message "moving joint 4 back inside its limits" (joints listed 1-based, ", "-joined).
RecoverResult recover_joint_limits();
// Any thread. kRecovering fills to_go/message from the latest snapshot.
JointLimitsStatus joint_limits_status();
```

**Design inside the Supervisor (decisions the code must follow):**
- State under a new leaf mutex `limits_mtx_` (never take another lock under it): `JointLimitsStatus limits_`, `JointVec recovery_target_`, `std::array<bool,7> recovery_moving_`.
- A check is *armed* by `arm_limits_check()`: `limits_check_after_ = snap_.version(); limits_check_pending_ = true;` (both atomics). Armed from: `start()`, `on_link_state(kRunning)`, `clear_contact()` (after its existing body), `close_stream()` (after the teardown), and in the sampler wherever the arm goes idle: trajectory completion, a cancel that reset the executor, and the halt block.
- The sampler evaluates once per tick, just before step 1 (drain), when all hold: pending, `ready_`, `!contact_latched()`, `!have_active`, `!stream_open_`, state ≠ `kRecovering`, `snap_.version() != limits_check_after_`, `snap_.load(fb)` succeeded. Then: pending = false; `overshoot = limit_overshoot(fb.q, q_lower_, q_upper_)`; `jog = startup_jog_eligible_.exchange(false)`; state = `any_out ? kOutOfLimits (message) : kWithin`; if out and `jog` and every `|overshoot| ≤ kStartupJogMax` and the probe is not engaged → `queue_recovery()`.
- `startup_jog_eligible_` (atomic, starts true) is also cleared by `on_link_state(kFaulted)` and by `clear_contact()`. Consumed by the first evaluation, so a reconnect later never jogs.
- `queue_recovery()` (caller holds nothing): under `limits_mtx_` set `kRecovering`, compute `recovery_target_`/`recovery_moving_` from the current snapshot; then under `q_mtx_` push `Inbound{recovery = true}`.
- `Inbound` gains `bool recovery = false`; the sampler gains `bool active_recovery`. A new private `void settle_goal(const GoalId&, bool recovery, const TrajectoryResult&)` routes: recovery → `finish_recovery()`, else `action_.settle`. Every existing `action_.settle(in.id, r)` in the drain and `action_.settle(active_id, r)` in the halt/preempt/completion paths goes through it. `publish_feedback` is skipped for the recovery.
- Drain order for a `recovery` entry, after the existing `in.halted` branch (which now routes through `settle_goal`): if `!ready_ || contact_latched() || probe()` → `finish_recovery()`; else build `in.goal` = `{trajectory = recovery_trajectory(fresh q, q_lower_, q_upper_), control_mode = kPosition, preemption = kLatestWins, path_tolerance = Constant(kRecoveryPathTolerance), speed_scale = 1.0}`; empty trajectory → `finish_recovery()`; otherwise fall through the normal pipeline (mode switch with settle, halt-during-settle check, submit). On submit set `active_recovery = true`.
- Drain gate for ordinary goals (after `in.halted`/`in.cancel`, before the stream check): state ≠ `kWithin` → settle `kInvalidGoal` with the limits message.
- A cancel while `active_recovery` → ignored (`continue`, executor untouched).
- `finish_recovery()` (sampler only): read the snapshot (fallback `q_meas`), recompute overshoot, set `kWithin`/`kOutOfLimits`, `++recoveries_done`, `active_recovery = false`.
- Refusals: `on_trajectory_goal` → `kReject` when state ≠ `kWithin`; `on_stream_open` → `{false, kStreamRejected, message}` when out (`"a recovery is running"`-style message when `kRecovering`: use the recovering message); both checked after the existing ready/contact checks. `on_gripper_setpoint` unchanged.

- [ ] Step 1: Failing tests in `joint_limits_supervisor_test.cpp` (joint index 3, URDF ±2.66):
  - `JointLimitsSupervisor.LargeOffsetRefusesGoalsAndStreamsNotGripper`: start `q[3]=-2.90`; within 0.5 s status `kOutOfLimits`, message `"joint 4 is 0.240 rad past its lower limit; call /recover_joint_limits"`; `on_trajectory_goal` (a valid 2-point position goal) → `kReject`; `on_stream_open` (joint position, kPosition, timeout 0.5) → `!accepted`, `error_code == kStreamRejected`, `message ==` the status message; `on_gripper_setpoint` changes the gripper target (as in the existing gripper Supervisor tests); `q[3]` still `-2.90` after 0.5 s (no jog, no jump).
  - `JointLimitsSupervisor.RecoverMovesOnlyOffendersWithinSpeedEndsWithin`: same start; `recover_joint_limits()` → accepted; poll the snapshot every 1 ms: joints ≠ 3 constant, `q[3]` non-decreasing, speed over every 20 ms window ≤ `kRecoverySpeed * 1.05`; within 6 s status `kWithin`, `recoveries_done == 1`, `q[3]` within 1e-3 of `-2.61`; a goal is now accepted.
  - `JointLimitsSupervisor.RecoverRefusedWhenNothingToDo` (start within → message `"nothing to recover: every joint is within its limits"`) and `…RefusedWhileEstopped` (out, probe true → `"e-stop engaged"`, state stays `kOutOfLimits`).
  - `JointLimitsSupervisor.RecoverFromImpedanceHoldNoStep`: start `q[3]=-2.90` with the RT thread NOT yet running; `sup.start()`; open and close an impedance joint-position stream (state is still `kWithin` before the first check; the open's mode request stays pending); `run_rt()`; wait `kOutOfLimits`; assert the executor runs impedance (via the stream status/`on_query_stream` or an exec accessor if one exists; otherwise document the reasoning in the test); `recover_joint_limits()`; poll the snapshot every 1 ms through the switch: `q[3]` never below `-2.90 - 1e-9` and never changes more than `0.002` between polls; ends `kWithin`.
  - `JointLimitsSupervisor.HaltDuringRecoveryEndsIt`: start `-2.90`, recover, after 0.3 s `on_halt(HaltReason::kOperatorRequest)` → within 0.2 s `recoveries_done == 1`, state `kOutOfLimits` with the overshoot measured now (smaller than 0.240).
  - `JointLimitsSupervisor.CancelDoesNotStopRecovery`: recover, `on_trajectory_cancel` with any id after 0.3 s → still ends `kWithin`.
  - `JointLimitsSupervisor.ReturnToIdleOutOfLimits`: start within (`q=0`), stop RT, `sim.set_joint_positions(q[3]=-2.90)`, restart RT, open+close a stream (an idle return) → `kOutOfLimits`.
- [ ] Step 2: Run `--gtest_filter='JointLimitsSupervisor*'` → FAIL (no such API).
- [ ] Step 3: Implement as specified above. Keep every new comment short; match the file's style.
- [ ] Step 4: Run `JointLimitsSupervisor*`, then the full suite (the Supervisor, contact, arbiter and integration tests must stay green; existing fixtures start within limits so the new check passes there).
- [ ] Step 5: Commit the supervisor + test + CMake paths — `supervisor: out-of-limits state, refusals, recover_joint_limits() on the trajectory path`.

### Task 6: Startup jog

**Files:** `src/interface/supervisor.cpp` (if Task 5 did not already finish the jog branch), `tests/interface/joint_limits_supervisor_test.cpp`

- [ ] Step 1: Failing tests:
  - `JointLimitsSupervisor.StartupJogFixesSmallOffset`: start `q[3]=-2.76`, never call recover → within 4 s `kWithin`, `q[3]` within 1e-3 of `-2.61`, `recoveries_done == 1`, speed bound as above.
  - `…StartupJogSkippedForLargeOffset`: `-2.90` → `kOutOfLimits` for 1 s, `q[3]` unchanged.
  - `…StartupJogSkippedWhileEstopped`: `-2.76`, probe true before `start()` → `kOutOfLimits` for 1 s; then probe false → still no motion (eligibility consumed).
  - `…NoJogAfterReconnect`: start `q=0` (first check consumes eligibility), stop RT, set `q[3]=-2.76`, `on_link_state(kConnecting)`, `on_link_state(kRunning)`, restart RT → `kOutOfLimits`, no motion for 1 s.
  - `…NoJogAfterFaultClear`: `sup.start()`, `on_link_state(kFaulted)`, `on_link_state(kRunning)` before the RT thread runs, `q[3]=-2.76` → `kOutOfLimits`, no motion.
- [ ] Step 2: Run → FAIL where not yet implemented. Step 3: Implement. Step 4: Full suite PASS + `RtSafety*` PASS.
- [ ] Step 5: Commit — `supervisor: startup jog at first connect for offsets up to 0.15 rad`.

### Task 7: Driver docs and changelog

**Files:**
- Create: `docs/guide/fault-recovery.md` (the operator view: what out-of-limits means, the refusal text, `recover_joint_limits()`, the startup jog rule, the no-jump clamp, the values from Task 3)
- Modify: `mkdocs.yml` (nav under the guide section), `docs/reference/api.md` (`JointPositionMode` clamp paragraph; new `### Joint limits — interface/joint_limits.h` and the three Supervisor methods; `SimTransport::set_position_tracking`; `Arbiter::estopped()`), `CHANGELOG.md` (`## [Unreleased]` → `### Added` / `### Changed`), spec status line ("implemented on feat/arm-fault-recovery")
- [ ] Step 1: Write. Step 2: `uv run --with mkdocs --with mkdocs-material mkdocs build --strict` → no warnings about the new page. Step 3: Commit the doc paths — `docs: arm fault recovery guide, API reference, changelog`.

### Task 8: Driver PR and issue comments

- [ ] Step 1: Full suite + `RtSafety*` on the final branch; run `unslop` over the PR body; `git push -u origin feat/arm-fault-recovery`; `gh pr create --draft --base dev` with: summary, the before/after benchmark table, tested-vs-untested inventory (sim only; nothing on the arm), the review-focus items, "ros2 PR follows".
- [ ] Step 2: Append the design's attended on-arm checks to driver#118 as a comment (unslopped): boot from park (startup jog, no jump); a joint pushed out during a contact float then "Recover arm"; contact stop with and without a hand still on the arm; red button pressed and released; a web-app takeover.
- [ ] Step 3: Comment on rammp-org/rammp-orchestrator#9 (unslopped, plain): `Joint limits` at ERROR should count as an arm error, the same as `Arm link` and `Contact detection`.

---

## Part 2 — kinova-gen3-ros2 (checkout `~/atdev/kinova-gen3-ros2-recovery`, a `git worktree` of `~/atdev/kinova-gen3-ros2` on branch `feat/arm-fault-recovery` from `origin/dev`)

The branch name matches the driver's on purpose: ros2 CI (`build.yml`) resolves a same-named companion branch in kinova-gen3-driver and builds against it (`CORE_REF`). Facts below are from `origin/dev` @30b5dcb.

### Task 9: `/recover_joint_limits` and the `Joint limits` diagnostics task (C++ node)

**Files:**
- Create: `kinova_gen3_ros2/include/kinova_gen3_ros2/joint_limits_server.h`, `kinova_gen3_ros2/src/joint_limits_server.cpp`, `kinova_gen3_ros2/test/joint_limits_server_test.cpp`
- Modify: `kinova_gen3_ros2/CMakeLists.txt` (library + `ament_add_gtest(joint_limits_server_test …)` like `link_server_test`, lines 155-158), `kinova_gen3_ros2/src/bringup_node.cpp`, `kinova_gen3_ros2/src/ros2_backend.cpp` + `include/.../ros2_backend.h`, `include/.../planned_move_server.h`, `docs/interface.md`, `CHANGELOG.md`

**Interfaces (Produces):**
```cpp
namespace kinova_gen3_ros2 {
inline constexpr std::chrono::seconds kRecoverWait{30};
// OK "within limits"; WARN the recovering message; ERROR the out-of-limits message.
// Keys: state, overshoot_rad (7 values, same list format contact_diagnostics uses for
// residual_nm), to_go_rad, recoveries_done.
void joint_limits_diagnostics(const kinova::interface::JointLimitsStatus&,
                              diagnostic_updater::DiagnosticStatusWrapper&);
class JointLimitsServer {
 public:
  JointLimitsServer(rclcpp::Node::SharedPtr node,
                    std::function<kinova::interface::RecoverResult()> recover,
                    std::function<kinova::interface::JointLimitsStatus()> status,
                    const std::atomic<bool>& stop);
};
}
```
- `/recover_joint_limits` (`std_srvs/Trigger`, relative name `recover_joint_limits`, own MutuallyExclusive callback group like `LinkServer::clear_group_`): read `status().recoveries_done`, call `recover()`; refused → `success=false`, the refusal message. Accepted → poll `status()` every 20 ms until `recoveries_done` moves, `stop` is set, or `kRecoverWait`; reply `success = state == kWithin`, message `"within limits"` or the status message; timeout `"recovery requested; no outcome within 30 s: <status message>"`; `stop` → `"stopping"`. Every reply logged `RCLCPP_INFO "/recover_joint_limits: %s"`.
- Its own `diagnostic_updater::Updater` with `add("Joint limits", …)`, hardware id `kinova_gen3`, as `LinkServer` does. Log a WARN on each change of state with the message (this is the "logged" half of the goal refusal).
- `bringup_node.cpp`: `sup.set_estop_probe([&arb] { return arb.estopped(); });` after `arb` (line ~388) and before `sup.start()` (line 458); construct `JointLimitsServer` next to `LinkServer` with `[&sup] { return sup.recover_joint_limits(); }` / `[&sup] { return sup.joint_limits_status(); }`. Add `/recover_joint_limits` to the startup banner's service list (line ~502).
- Goal refusals: `Ros2Backend` and `PlannedMoveServer` get `void set_limits_status(std::function<kinova::interface::JointLimitsStatus()>)`; where the sink's reject is turned into REJECT (`ros2_backend.cpp:97-100`) or `"supervisor rejected planned trajectory"` (`planned_move_server.h:362`), when the status is not `kWithin`, log `"rejecting goal: <message>"` / settle `kInvalidGoal` with the message. bringup wires it next to `set_command_sink`.

- [ ] Step 1: Failing tests (`joint_limits_server_test.cpp`, fakes in the test): `JointLimitsDiagnostics.EachStateMapsToItsLevel` (levels + exact messages + keys); `JointLimitsServerTest.RefusalIsRepliedVerbatim`; `…AcceptedWaitsForTheOutcome` (fake bumps `recoveries_done` after 100 ms with state kWithin → success, "within limits"); `…StillOutAfterRecoveryFails` (bumps with kOutOfLimits → success=false, the message); `…DiagnosticsTaskIsPublished` (as `ContactServerTest.DiagnosticsTaskIsPublished`).
- [ ] Step 2-4: build + `colcon test --packages-select kinova_gen3_ros2` (local scratch Jazzy workspace if it builds; CI is authoritative: Humble image).
- [ ] Step 5: `docs/interface.md`: `/diagnostics` row lists `Joint limits` (seven tasks); `/recover_joint_limits` row in `## Services` after `/clear_faults`; a `### Joint limits` section after `### Contact stops` with the level/message table and keys, the refusals, the startup jog, and the note that goals stay a plain reject with the reason in the log and the task. `CHANGELOG.md` Unreleased. Commit.

### Task 10: The recovery engine (`kinova_gen3_recovery`, new ament_python package)

**Files:**
- Create: `kinova_gen3_recovery/package.xml` (ament_python; exec_depend `rclpy`, `std_srvs`, `diagnostic_msgs`, `rammp_orchestrator_interfaces`, `rammp_ui_bridge_interfaces`; test_depend `python3-pytest`), `setup.py` (entry point `arm_recovery_engine = kinova_gen3_recovery.node:main`), `setup.cfg`, `resource/kinova_gen3_recovery`, `kinova_gen3_recovery/__init__.py`, `kinova_gen3_recovery/health.py`, `kinova_gen3_recovery/engine.py`, `kinova_gen3_recovery/node.py`, `test/test_health.py`, `test/test_engine.py`, `README.md`
- Modify: `.github/workflows/build.yml` (add `kinova_gen3_recovery` to both `colcon test --packages-select` lists), `Dockerfile` only if the package is not picked up by the existing `colcon build`, `docs/` (a recovery-engine page + `_meta.js`), `CHANGELOG.md`

**Split (so the logic is tested without ROS):**
- `health.py` (pure): `ArmHealth` dataclass built by `health_from_diagnostics(statuses: list[dict])` from the three tasks `Arm link`, `Contact detection`, `Joint limits` (each `{name, level, message, values: dict}`), and `classify(h) -> Case` returning the first true row, in the design's table order: `UNREACHABLE` (link STALE/`connecting`), `CONTACT_STOP` (contact ERROR), `ARM_FAULT` (link ERROR, reason "the arm reports a fault"), `FAULT_PERSISTS` ("fault persists after clear"), `TAKEN_OVER` ("the base left low-level servoing"), `CONNECTION_DROPPED` ("connection lost: …"), `OUT_OF_LIMITS` (Joint limits ERROR), `RECOVERING` (Joint limits WARN), `HEALTHY` (all three OK). Plus `still_pressing(h) -> bool` (any live `residual_nm[i] >= thresholds_nm[i]`), and `panel_for(case, first: bool) -> dict` with `{"title", "body", "buttons"}` (button `recover` "Recover arm" first time, "Try again" after; no buttons for UNREACHABLE/RECOVERING). The plain messages: "Waiting for the arm", "Something is still touching the arm", "Check that the red button on the arm is released", "Moving the arm back inside its limits".
- `engine.py` (pure): `RecoveryEngine(ports)` with `run(cancelled: Callable[[], bool]) -> Outcome` implementing the design loop: read → classify → if HEALTHY write `system_status.arm = {"state": "normal"}` and return SUCCESS; else show the panel (only re-sent when the case or first/try-again changes), send `Progress` at most every `progress_period_s` (default 10 s, well under the 120 s timeout), and on tap run the case's step (`clear_faults()` / `recover_joint_limits()`), then re-read. Contact stop with `still_pressing` keeps the button with "something is still touching the arm" and does not call clear. After any clear, the next read picks `OUT_OF_LIMITS` up by itself. Never returns FAILED; returns CANCELLED only when `cancelled()` (hibernate). `ports` is a Protocol: `health()`, `show(panel) / cancel_panel()`, `poll_button() -> str | None`, `clear_faults() -> (bool, str)`, `recover_joint_limits() -> (bool, str)`, `progress(phase, pct, message)`, `write_arm_normal()`, `now()`, `sleep(s)`.
- `node.py` (rclpy): node name `arm_recovery`; subscribes `/diagnostics` (keeps the latest status per task name); `/clear_faults` and `/recover_joint_limits` Trigger clients; registers via `/rammp_orchestrator/register_system_engine` (`SystemCapabilityManifest(engine_id="arm_recovery", display_name="Arm recovery", recovers_domains=["arm"], required_resources=["arm"])`) with a 5 s heartbeat timer skipped while executing; serves `~/execute_action` (`ExecuteAction`, Progress feedback, Result `STATUS_SUCCESS`/`STATUS_CANCELLED`) and `~/hibernate` (sets the cancel flag); the panel goes through `rammp_ui_bridge_interfaces/action/RequestUserInput` on `/ui_bridge_node/request_user_input` with the execute goal's token, `request_json = {"panel_json": json.dumps(panel), "objects": [], "selected_instance_id": ""}`, the button arriving as `result_json {"status":"button","button_id":…}`, cancelled via `cancel_goal_async`. Modelled on `rammp_orchestrator/ros/system_engine_node.py` (orchestrator origin/dev); write_world_state via `/rammp_orchestrator/write_world_state` (`updates_json`), read-merge-write like `_RemoteSystemWorldStateProxy`.

- [ ] Step 1: Failing tests (`pytest`, no rclpy): `test_health.py` — one test per table row from faked diagnostics dicts, plus the ordering (contact stop + link faulted → CONTACT_STOP first), `still_pressing`. `test_engine.py` with a fake ports object and a fake clock: each row's tap does the right call; "Try again" after a failed clear (FAULT_PERSISTS) and the label change; contact stop still pressing → no clear, message; clear then joint out → recover called next; self-clearing (arm healthy without a tap → panel cancelled, SUCCESS, normal written); feedback cadence (fake clock: no gap > 10 s between progress calls over a 300 s wait); UNREACHABLE shows no button and polls; hibernate → CANCELLED.
- [ ] Step 2: `uv run --with pytest pytest kinova_gen3_recovery/test -q` → FAIL. Step 3: implement. Step 4: PASS.
- [ ] Step 5: Commit; docs page + CI list.

### Task 11: ros2 PR, comments

- [ ] Push `feat/arm-fault-recovery` in both repos (driver first); unslop the ros2 PR body; `gh pr create --draft --base dev`; body says it depends on the driver PR and that CI builds against the same-named driver branch. Watch the ros2 CI `smoke` job (the only Humble build + colcon test); fix until green.

---

## Execution notes (reconciled with the code)

- Task 2's tests live in the existing `JointPosition` suite (`JointPosition.Past*`), not a new `JointPositionMode` suite.
- Tasks 5 and 6 landed as one commit: the startup jog is the same evaluation step as the out-of-limits check.
- `limits_refusal()` and `settle_goal()` are the two private helpers the drain and the pre-checks share; `finish_recovery()` reads the snapshot itself (a torn read keeps the last overshoot).
- #125 review follow-ups, after the plan: `JointLimitsStatus::checked` and the refusal until a run's feedback has been checked (`limits_refusal_message()`); `plan_recovery()` built in `build_recovery()` from one read after the mode settle, with the startup cap re-applied there; `JointPositionMode::hold_measured()` for a recovery that did not arrive (`recovery_arrived()`). Tests: `JointLimitsSupervisor.*HoldsWhenTheObstructionGoes`, `…NothingAdmittedBeforeTheFirstFeedbackOfTheRun`, `…ReconnectAdmitsNothingUntilTheNewRunsFeedback`, `…StartupJogCapIsRecheckedOnTheMeasurementItMovesFrom`, `…RecoveryAcceptedAcrossAReconnectDoesNotRunOnTheOldSnapshot`, `…ANonFiniteFrameDoesNotCheckTheRun`, `…ThroughArmLinkNothingIsAdmittedOnThePreOutageSnapshot` (a real `ArmLink`), `RecoveryEstopRace`, `JointPosition.HoldMeasured*`, `JointLimits.PlanRecovery*`. x86 sim `benchmark_joint_position` before/after (hold, track, past-limit): compute p50 32 ns and p99 64-256 ns on both, inside run-to-run noise; Jetson numbers not taken.
- The speed check in `RecoverMovesOnlyOffendersWithinSpeedEndsWithin` and `StartupJogFixesSmallOffset` is no longer the windowed one of Tasks 5 and 6. That one timed its windows by frames x 1 ms, and a loop off an RT kernel loses frames without making them up, so it read 0.105 to 0.116 rad/s from an arm doing 0.100. The tests now keep a trace of every exchange with its steady-clock time and hold it against the plan (cubic, `T = 1.5 d / kRecoverySpeed`) started when the recovery was asked for: never ahead of it (so never faster than it over any time from the start, and not arrived before `T`), and no more than 20 mrad behind it, which is the allowance for scheduling and the most the arm can make up faster than the plan. Measured lag: 0.3 to 0.5 mrad idle, under 1 mrad with 96 copies at once, 4 mrad with 24 copies on one core, the same on 2b25702. `RecoveryEnvelope.*` run the check on made-up runs (late with lost frames passes; 2 % fast fails). `JointLimits.RecoveryTrajectorySpeedBound` is still the bound on the plan itself.
- Before/after benchmark (x86 sim, 3 × 10 s per scenario): hold p99 compute 61 → 71-80 ns, other percentiles within run-to-run noise, 0 overruns, 0 drops. Table in the driver PR.
