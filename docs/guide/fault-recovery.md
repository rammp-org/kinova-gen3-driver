# Fault recovery — joints past their limits

The arm can end up with a joint outside the driver's position limits: it parks
with joint 4 at about −2.674 rad, past the ±2.57 limit, and a contact float or an
arm fault can leave a joint out too. This page covers what the driver does about
it. The design is
[`2026-11-28-arm-fault-recovery-design.md`](../superpowers/specs/2026-11-28-arm-fault-recovery-design.md);
the other failures the "Recover arm" button handles (contact stops, arm faults, a
dropped link) are cleared with `/clear_faults` as before.

## The driver never jumps a joint

Position mode clamps its reference to the joint limits **widened to wherever the
reference already is**. A joint that enters position mode past a limit is held
exactly where it was measured. From there the command can stay put or move
inward, never outward, and it never steps. Once the joint is back inside, the
limits apply as before. Inside the limits nothing changes.

Before this change the first command after entering position mode was the limit
itself: a step equal to the overshoot (0.10 rad at park) at full stiffness.

## Out of limits: refused until recovered

The `Supervisor` checks measured joint angles against the URDF limits
(`Dynamics::joint_limits()`):

- at every run start: `start()`, the link coming back to running (first connect,
  a reconnect, after `/clear_faults`), a contact clear;
- every time the arm returns to the idle hold: a goal finishing, a cancel, a
  halt, a stream closing.

A joint more than **0.01 rad** past a limit puts it **out of limits**. Then:

- Trajectory goals (and so presets and GoTo moves) are refused. A goal is a plain
  reject, as before (`GoalResponse` has no payload); a goal accepted just before
  the check settles `INVALID_GOAL` with the reason.
- Stream opens are refused with `kStreamRejected` and the reason in the message:
  `joint 4 is 0.104 rad past its lower limit; call /recover_joint_limits`.
- Gripper setpoints are still accepted. The gripper doesn't move the joints, and
  you may want to let go of something.
- E-stop, arm faults and contact detection behave exactly as before.

Joints are not checked in the middle of a goal; compliant modes have their own
clamps.

## Recovering

`Supervisor::recover_joint_limits()` (the node's `/recover_joint_limits`) is
accepted only while out of limits, with the link running, no contact stop
latched and the e-stop not engaged. It runs a joint trajectory, in position mode,
through the ordinary trajectory executor:

- only the joints that are out move, each to **0.05 rad** inside the limit it was
  past; the others hold where they are;
- the peak speed is **0.1 rad/s** (the global speed scale can only slow it), with
  zero velocity at both ends;
- if the idle hold was impedance, this is an impedance-to-position switch, and
  the position mode enters at the measured position, so there is no step.

While it runs the state is **recovering**, and goals and stream opens are still
refused. When it ends the limits are checked again from measured q: **within**,
or out of limits again (a blocked joint, for example). A contact stop, a fault,
an e-stop or any other halt ends it the same way. A client's trajectory cancel
does not: the recovery belongs to no client.

## The startup jog

On the process's **first** successful connect only, if every joint that is out is
within **0.15 rad** of its limit, the driver runs the same recovery without being
asked. Park is about 0.10 rad out, so booting from park fixes itself.

There is no startup jog:

- for a larger offset, which waits for `/recover_joint_limits`;
- after a fault, a clear or a reconnect, even a small offset;
- if the e-stop is engaged at that first check (the button covers it).

This is the only motion the driver starts by itself.

## Reading the state

`Supervisor::joint_limits_status()` returns the state (`kWithin`,
`kOutOfLimits`, `kRecovering`), the signed overshoot per joint from the last
check, the distance still to go per moving joint while recovering, the message,
and `recoveries_done`, which goes up by one each time a recovery ends, after the
state has been re-set. The node publishes it as the `Joint limits` diagnostics
task.

| State | Message |
|---|---|
| within | (none) |
| recovering | `recovering: joint 4, 0.06 rad to go` |
| out of limits | `joint 4 is 0.104 rad past its lower limit; call /recover_joint_limits` |

## Values

From `interface/joint_limits.h`:

| Constant | Value | Meaning |
|---|---|---|
| `kLimitTolerance` | 0.01 rad | how far past a limit before a joint counts as out (no flapping on a joint parked on its limit) |
| `kRecoveryMargin` | 0.05 rad | where a recovery leaves the joint, inside the limit |
| `kRecoverySpeed` | 0.1 rad/s | peak joint speed of a recovery |
| `kStartupJogMax` | 0.15 rad | largest overshoot the startup jog fixes |
| `kRecoveryPathTolerance` | 0.2 rad | divergence guard: a blocked joint ends the recovery |
