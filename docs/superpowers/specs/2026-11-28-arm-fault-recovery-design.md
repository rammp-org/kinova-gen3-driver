# Arm fault recovery: a "Recover arm" button and the driver pieces behind it

Date: 2026-11-28. Status: design approved 2026-11-28; implemented on driver `feat/arm-fault-recovery` (plan: `docs/superpowers/plans/2026-11-28-arm-fault-recovery.md`).
Tracks: rammp-org/rammp-deployments#147. Supersedes the open design in driver#116 (and #87).
Depends on: rammp-org/rammp-orchestrator#9.

## Why

The December demo needs the arm to come back from a fault without someone opening the
Kinova web app or hand-guiding it. The orchestrator now has a system/recovery engine
type (rammp-orchestrator `origin/dev`, PR #8) for exactly this, but nothing implements
it for the arm.

The common case is not a dramatic fault. The arm parks with joint 4 at about −2.674 rad,
past the driver's ±2.57 limit, so every boot from park starts out of limits. Today the
driver jumps such a joint back to the limit in one step at full stiffness (see
"Today" below), and cuRobo refuses to plan from park.

## Goals

- One user action recovers the arm: a **"Recover arm"** button, shown by the recovery
  engine, that handles every recoverable failure type.
- The driver never jumps a joint. A joint past its limit is held where it is.
- While any joint is past its limit, the driver refuses ordinary motion until recovered.
- Recovery motion is small, slow, and moves only the joints that are out.
- At first startup, a small out-of-limits offset (the park pose) is fixed without a tap.
- If recovery doesn't work, the user can keep trying. The engine never gives up by
  itself.

## Non-goals

- The software `/estop`. It is engaged on purpose and only its sender clears it.
- Failures of a single goal (path/goal tolerance, planning failed, a stream's IK fault).
  The arm is healthy; the engine that sent the goal handles those.
- Decoding Kinova's internal fault banks. The driver's own states are enough (below).
- Widening the gap between the driver's limits and the firmware's. Faults are rare in
  practice; this is a possible follow-up, not part of this work.
- Resuming an interrupted goal after recovery. The driver never does this today and
  won't start.
- Resetting contact thresholds a capability left changed (driver#102).

## Anti-goals (would make this a failure even if it works)

- Any step change in a joint command, at any time, including on entry with a joint
  outside its limit.
- The driver moving the arm by itself after a fault, a clear or a reconnect. The only
  unprompted motion is the startup jog, at first connect, for small offsets.
- Allocation, locks or blocking added to the RT path.
- A state where the user is stuck with no button and no way forward.

## Today (what this changes)

- **The jump.** Position mode's final guard clamps the reference into the limits every
  cycle (`src/joint_position_mode.cpp:219`), after the rate limit and the following-error
  leash. With a joint outside a limit at entry, the first command is the limit itself:
  a step equal to the overshoot (0.10 rad at park) at full stiffness.
- **Fault reporting.** The driver ORs the actuator and base fault banks into one
  `fb.fault` bit (`src/kortex_transport.cpp:171-184`). It does tell apart its own
  states: contact stop (latched, float), link `faulted` with a reason ("the arm reports
  a fault", "the base left low-level servoing", "connection lost: …", "fault persists
  after clear"), link `connecting`, and e-stop. All are on `/diagnostics` (`Arm link`,
  `Contact detection`) and `/control_status`.
- **Torque.** The driver never faults on torque. It clamps torque (impedance, float) and
  joint speed (`max_qd`) and carries on. A torque problem therefore shows up either as a
  contact stop (our momentum observer) or as an opaque Kinova arm fault.
- **The orchestrator** does not subscribe to anything from the arm; `system_status.arm`
  changes only when an engine writes it. orchestrator#9 fixes that.

## Approaches considered

**Where the button lives.** (a) In the recovery engine: it shows "Recover arm" through
the UI bridge and waits for the tap. (b) In the orchestrator: it shows the button and
only calls the engine on tap. **Picked (a)** (Swapnil): no orchestrator change, and all
recovery behaviour sits in one place. The orchestrator calls the engine once per fault
episode, so the engine keeps itself alive with progress feedback while it waits.

**What the driver does with a joint past its limit.** (a) Hold it where it is and accept
ordinary moves that bring it back in. (b) Hold it and refuse every ordinary command until
an explicit recovery. **Picked (b)** (Swapnil): one way out, easy to test, and (a) would
need every control mode to check "heading inward?" at 1 kHz.

**How the driver performs the recovery motion.**
1. A slow joint trajectory for just the offending joints, run on the existing
   trajectory executor and position mode. The only RT change is the no-jump clamp.
2. A dedicated recovery `ControlMode`. Matches the "new behaviour is a new mode" rule,
   but duplicates position mode plus a trajectory and adds a mode switch, which is
   where #92/#117/#121 came from.
3. Do it in the ROS node. The refusal has to live in the driver anyway, so the logic
   would be split across repos.

**Picked 1** (Swapnil, 2026-11-28). Note it still switches modes when the idle hold is
impedance (impedance to position), so that path is covered in the tests.

**Where the engine lives.** kinova-gen3-ros2 (Swapnil), as its own capability engine,
not in rammp-kitchen-capability-engines and not inside the driver.

## Design

### The failure types and what "Recover arm" does

The engine reads `/diagnostics` and `/joint_states` to decide which case it is in. More
than one can be true at once (a contact stop survives a link fault); handle them in the
order listed, re-reading state after each step.

| Failure | How the engine tells | What the tap does |
|---|---|---|
| Arm unreachable | `Arm link` `connecting` | No button. Show "Waiting for the arm" and poll. When the link comes back it reads `faulted`, and the button appears. |
| Contact stop | `Contact detection` ERROR, with joint and residual | Check the live `residual_nm` is below `thresholds_nm` on every joint (nothing still pressing). If not, say "something is still touching the arm" and keep the button. Otherwise `/clear_faults`. If it trips again, same message. |
| Arm fault | `Arm link` `faulted`, "the arm reports a fault" | `/clear_faults`. On "fault persists after clear", tell the user to check that the red button on the arm is released, and offer "Try again". |
| Arm taken over | `faulted`, "the base left low-level servoing" | `/clear_faults`. |
| Connection dropped | `faulted`, "connection lost: …" | `/clear_faults`. |
| Joint past its limit | the new `Joint limits` task ERROR (below) | `/recover_joint_limits`. |
| Recovering (startup jog or a recovery in progress) | `Joint limits` WARN | No button. Show "Moving the arm back inside its limits" and wait. |

After any clear, check `Joint limits` and continue with `/recover_joint_limits` if a joint
is out (a contact float or an arm fault can leave one out). Every failed step keeps a
"Try again" button and a plain explanation on screen.

### Driver core (kinova-gen3-driver)

**1. No jump in position mode.** A joint's reference is never further outside a limit
than that joint's measured position, never moves outward, and never steps. Concretely:
on entry the reference is the measured position (as today); the final guard clamps
against bounds widened, per joint, to include the measured position when it is outside,
so the command can sit where the joint is or move inward, never outward. The target
clamp (line 192) uses the same widened bounds. Otherwise a trajectory sample outside the
limit is clamped to the limit and the reference runs there at `max_ref_speed` (~1.4
rad/s) instead of following the slow recovery trajectory. Within limits the behaviour is
unchanged. (My call, from the builder check.)

**2. An out-of-limits state in the Supervisor.** The Supervisor checks every bounded joint
against `[q_lower, q_upper]` (from `Dynamics::joint_limits()`) at every run start (first
connect, after a clear, after a reconnect) and every time the arm returns to the idle
hold. A joint more than a small tolerance past its limit puts the Supervisor in
`out_of_limits`, recording which joints and by how much.

While `out_of_limits` (or `recovering`):
- Goals, presets and stream opens are refused. The reason names the joint and the
  overshoot: `joint 4 is 0.104 rad past its lower limit; call /recover_joint_limits`.
  Stream opens carry it in `StreamOpenResult.message`. Goals stay a plain reject as today
  (`GoalResponse` has no payload; kinova-gen3-ros2#39): the reason is logged and shown on
  the `Joint limits` diagnostics task. No change to `GoalResponse` or the result codes, so
  the control API doesn't change. (My call, from the builder check.)
- Gripper setpoints are still accepted (my call: the gripper doesn't move the joints, and
  the user may want to let go of something).
- E-stop, arm faults and contact detection behave exactly as today.

Mid-goal excursions in compliant modes are not checked; those modes have their own
clamps. The check happens at the boundaries above only.

From a run start (`start()`, a reconnect) until the check has run on feedback from that
run, goals, stream opens and recoveries are refused (`waiting for arm feedback; try
again`): the snapshot left from before an outage is not where the arm is now. A failed
feedback read is refused the same way. (#125 review.)

**3. The recovery motion.** `recover_joint_limits()` on the Supervisor, accepted only in
`out_of_limits` with the link `running`, no contact latch and **no e-stop engaged**. The
e-stop gate today lives in the `Arbiter`, which wraps the Supervisor's `CommandSink`, so
recovery must go through the `Arbiter` or the e-stop state must reach the Supervisor.
Either way, recovery never starts while e-stopped. (My call, from the builder check.) If
the idle hold is impedance when recovery starts, this is an impedance-to-position switch:
the #117/#121 path, so cover it in the sim tests. It builds a joint
trajectory from the measured position in which only the offending joints move, each to
its limit minus a margin, at a fixed slow speed. The others hold where they are. It runs
through the normal trajectory executor in position mode. State becomes `recovering`, then
`ready` when the trajectory finishes and every joint is inside its limits. A contact stop,
fault or e-stop during recovery ends it the usual way and the state is re-evaluated at
the next run start.

The trajectory is built from one feedback read taken after any mode switch has settled,
never from a position cached by an earlier goal; a failed read ends the recovery without
motion. A recovery that ends short of its target (a blocked joint, a halt) re-anchors the
position hold at the measured position, so the arm does not move when the obstruction is
removed. (#125 review.)

**4. The startup jog.** On the process's **first** successful connect only, if every
offending joint is within 0.15 rad of its limit, the Supervisor runs the same motion
without being asked. Anything larger waits for `/recover_joint_limits`. After a fault, a
clear or a reconnect there is no startup jog. If the e-stop is engaged at first connect,
there is no startup jog either; the button covers it. This revises driver#116's decided rule
("the driver never starts this motion by itself") with this one exception, at Swapnil's
request: park is about 0.10 rad out, so it qualifies. The 0.15 rad cap is checked again
on the measurement the motion is built from (#125 review).

**RT contract.** The limit check is seven comparisons at boundaries, outside the cycle.
The clamp change is a few extra comparisons per joint per cycle, no allocation. The motion
reuses the existing trajectory path. `rt_safety_test` must stay green, and the benchmark
(`--csv`, p50/p99/p99.9/max, overruns) must be compared before/after the clamp change.

### ROS node (kinova-gen3-ros2, C++)

- `/recover_joint_limits` (`std_srvs/Trigger`, no token, like `/clear_faults`). Refused
  with a reason when there is nothing to recover, the link isn't `running`, a contact
  stop is latched, or the e-stop is engaged. Replies when the motion finishes or fails, with a bounded wait like
  `/clear_faults`.
- A new `Joint limits` diagnostics task: OK `within limits`; WARN `recovering: joint 4,
  0.06 rad to go`; ERROR `joint 4 is 0.104 rad past its lower limit; call
  /recover_joint_limits`. Key-values carry the per-joint overshoot.
- `docs/interface.md` and the driver's `docs/` updated in the same change.

orchestrator#9 should treat `Joint limits` at ERROR as an arm error alongside `Arm link`
and `Contact detection`. Add that to the issue.

### The recovery engine (kinova-gen3-ros2, new Python package)

Modelled on the orchestrator's `ros/system_engine_node.py` (the reference system engine),
with the real logic in place of the mock.

- **Registration.** Node name = `engine_id` (`arm_recovery`). Calls
  `/rammp_orchestrator/register_system_engine` with `recovers_domains=["arm"]` and
  `required_resources=["arm"]`, and repeats it every ~5 s as a heartbeat. Serves
  `~/execute_action` (`ExecuteAction`) and `~/hibernate`.
- **On execute.** `action_id` is the domain, `params_json` the error context, `token`
  the per-attempt token (also pushed to `ui_control` and `arm_control` by the
  orchestrator). Loop until the arm is healthy:
  1. Read `/diagnostics` and `/joint_states`; pick the case from the table above.
  2. Show a panel through the UI bridge's `RequestUserInput` (`ui_bridge_client.py`): a
     title, a plain message for the case, and a "Recover arm" (first time) or "Try again"
     button. Unreachable shows the message with no button.
  3. While waiting, send `Progress` feedback well under the orchestrator's 120 s timeout.
     If the arm becomes healthy on its own, cancel the panel and finish.
  4. On tap, run the steps for the case, then go back to 1.
- **Finishing.** When every arm task reads OK, write `system_status.arm =
  {"state": "normal"}` through `/rammp_orchestrator/write_world_state` (needed until
  orchestrator#9 lands; harmless after) and return SUCCESS. The engine does not return
  FAILED on its own; it ends with CANCELLED only if the orchestrator hibernates it.
- **Does not move the arm itself.** All motion goes through `/clear_faults` and
  `/recover_joint_limits`.

## Constraints

- Driver: C++17, RT-safety invariant, fail loud at startup. Host-agnostic.
- This is a backend/operator feature, allowed in driver 1.4.0 under the December API
  freeze (it adds a service and a diagnostics task; no change to the control API).
- `std_srvs/Trigger` keeps this out of the interfaces release chain. The engine needs
  `rammp_orchestrator_interfaces` (`RegisterSystemEngine`), present in interfaces v2.1.0
  and later, and `rammp_ui_bridge_interfaces`.
- Without orchestrator#9 nothing calls the engine automatically; until then test it by
  injecting `system_status.arm` with `write_world_state` (orchestrator
  `docs/MANUAL_TESTING.md`).
- On the real arm, motion is attended and confirmed per batch.

## Done when

- **Sim (driver gtest):** entering position mode with a joint outside its limit produces
  no step (first command equals the measured position) and never moves outward; goals and
  stream opens are refused while out of limits, gripper setpoints are not;
  `recover_joint_limits` moves only offending joints, within the speed bound, and ends in
  `ready`; recovery and the startup jog are refused while e-stopped; recovery from an
  impedance idle hold switches to position without a step; the startup jog runs on first connect for ≤ 0.15 rad and not for larger
  offsets, nor after a clear or reconnect.
- **RT:** `rt_safety_test` green; benchmark before/after compared and recorded.
- **Engine:** tests against faked `/diagnostics` cover every row of the table, the
  "Try again" loop, the self-clearing fault, and the feedback cadence.
- **On the arm, attended** (append to driver#118): boot from park (startup jog, no jump);
  a joint pushed out during a contact float, then "Recover arm"; a contact stop with and
  without a hand still on the arm; the red button pressed and released; a web-app
  takeover.

## Left to the builder

- The tolerance before a joint counts as out (it must not flap on a joint parked on its
  limit; start around 0.01 rad), the margin inside the limit to recover to (start around
  0.05 rad), and the jog speed (start around 0.1 rad/s).
- Exactly how the widened clamp bounds are carried (per-entry snapshot vs. per cycle).
- `/recover_joint_limits` wait bound and reply wording.
- Package and node layout for the engine within kinova-gen3-ros2.

## Open, outside this work

- Park sits about 0.094 rad past the −2.58 firmware limit Swapnil gave for joint 4, so
  the firmware limits may differ by mode or from those numbers. kinova-gen3-ros2#49 reads
  the real ones. It matters only for whether Kinova's clear works with a joint past them,
  which the on-arm checks will show.
- `models/gen3_7dof_2f85.urdf` (tests, impedance benchmark) has limits wider than the
  firmware's (±2.41/±2.66/±2.23). Worth aligning separately.
