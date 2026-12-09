# Real-Time Tuning for a Steady Loop (Jetson AGX Orin)

A PREEMPT_RT kernel is necessary but **not sufficient** for a steady 1 kHz
control loop. This is a generic guide to the platform settings that determine
loop-timing stability — what each one is, why it matters, and how to set it on a
Jetson AGX Orin (tegra234, 12 cores; developed against kernel `5.15-rt-tegra`).
The goal: low and *bounded* wake jitter and no missed deadlines (a missed 1 kHz
deadline can trip the Gen3 watchdog and fault the arm).

> The scripts this guide runs — `rt_grant_once.sh`, `rt_setup.sh` and the
> `rt-setup.service` unit — live in
> [rammp-deployments/scripts](https://github.com/rammp-org/rammp-deployments/tree/main/scripts),
> because every RT process on the chair needs them, not just this driver. Paths
> below are relative to wherever you cloned that repo.

Throughout, the examples pin the RT loop to **core 11** — pick the
highest-numbered core on your machine and substitute it everywhere.

## What to audit before trusting timing numbers

A capable RT kernel with max power is still not enough. On a stock Jetson the
items below default to settings that show up as tail latency / jitter; audit and
fix each one before recording any numbers.

| Setting | Stock / untuned default | Want | Set in |
|---|---|---|---|
| PREEMPT_RT kernel | (must be flashed) | `/sys/kernel/realtime == 1` | kernel |
| Power model | varies | MAXN (all cores, no cap) | §A |
| CPU governor | `schedutil` (floating freq) | `performance` | §A |
| Clocks locked | not applied | locked at max (`jetson_clocks`) | §A |
| Core isolation | none | isolate ≥1 core | §B (boot) |
| Deep CPU idle | `c7` enabled (~5 ms exit) | disabled on RT cores | §A |
| RT throttling | `sched_rt_runtime_us = 950000` (95%) | `-1` (with isolation) | §A |
| `timer_migration` | `1` | `0` | §A |
| Transparent huge pages | varies | `never` | §A |
| `cyclictest` (`rt-tests`) | not installed | installed | §D |

Verify the kernel and a setting or two first:

```sh
cat /sys/kernel/realtime                                    # 1
uname -r                                                    # ...-rt-tegra
cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_governor   # schedutil (until tuned)
```

---

## Privilege model — run the driver without `sudo`

The driver must run as a normal user (no `sudo` at run time). What needs
privilege, and how each is granted *once* so the driver itself does the work:

| RT action | Where it happens | Privilege (granted once) |
|---|---|---|
| Core affinity (`--cpu`) | in `rt_system` | none |
| `mlockall` + lock memory | in `rt_system` | `memlock` rlimit |
| `SCHED_FIFO` priority | in `rt_system` | `rtprio` rlimit |
| Pin C-states (`/dev/cpu_dma_latency`) | in `rt_system` | udev rule on the device |

All four are **driver-local** (done in `rt_system::enable_rt()`); they only need
the user to *have permission*. Grant it once with:

```sh
sudo rammp-deployments/scripts/rt_grant_once.sh   # creates 'realtime' group, rtprio/memlock
                                        # limits, and the cpu_dma_latency udev rule
# log out + back in (group membership), then run the driver with NO sudo.
```

This is preferred over `setcap cap_sys_nice,cap_ipc_lock+ep` because the grant is
on the *user/group*, so it **survives every rebuild** — `setcap` is on the binary
inode and is wiped each time you recompile.

`enable_rt()` is best-effort: if the grant isn't in place it logs a note and runs
at `SCHED_OTHER` (the driver still *runs* without sudo, just without hard-RT
guarantees). Confirm success in the report: `policy: FIFO` and
`cpu_dma_latency: pinned@0us`.

The settings below (governor, clocks, isolation, throttling) are **not**
driver-local — they are CPU-/system-global and need root or a boot edit. They
improve the tail (especially under load) but aren't required for the driver to
run.

## A. Runtime tunings (scripted, non-persistent)

Run the provided script with `sudo`. It sets the governor, locks clocks,
disables deep idle, removes RT throttling, pins timers, disables THP, and nudges
IRQs off the RT core. **These reset on reboot.**

```sh
sudo rammp-deployments/scripts/rt_setup.sh 11   # 11 = the core you'll pin the loop to
```

Verify afterward:

```sh
cat /sys/devices/system/cpu/cpu11/cpufreq/scaling_governor   # performance
cat /proc/sys/kernel/sched_rt_runtime_us                     # -1
cat /sys/devices/system/cpu/cpu11/cpuidle/state*/disable      # 0 (WFI) then 1 (c7)
```

Why each (the script documents inline too):
- **`performance` governor + `jetson_clocks`** — a floating governor wakes the
  core at a low frequency and ramps up, adding variable latency to the first
  work after each sleep. Pinning at max removes that ramp.
- **Disable deep idle (`c7`, ~5 ms exit)** — between cycles the loop sleeps; if
  the core drops into a deep C-state, the wake can be delayed by milliseconds.
  Keep only `WFI` (~1 µs).
- **`sched_rt_runtime_us = -1`** — the default throttles RT tasks to 95% of a
  core; sleep-spin pacing busy-waits and can be throttled. Safe **only** with
  core isolation (otherwise a runaway RT thread can wedge the core).
- **`timer_migration = 0`, THP `never`** — remove timer bounce and khugepaged
  compaction stalls.

## B. Boot-time tunings (kernel cmdline — needs a reboot)

Core **isolation** is the single biggest win for tail latency and must be set on
the kernel command line. On the Jetson this is edited in
`/boot/extlinux/extlinux.conf` (not GRUB). Append to the `APPEND` line of the
primary boot entry (substitute your chosen core for `11`):

```
isolcpus=11 nohz_full=11 rcu_nocbs=11
```

- `isolcpus=11` — the scheduler won't place other tasks on core 11.
- `nohz_full=11` — stop the periodic scheduler tick on core 11 when one task
  runs (removes ~per-ms tick jitter).
- `rcu_nocbs=11` — offload RCU callbacks off core 11.

Then reboot and confirm:

```sh
cat /proc/cmdline | grep -o 'isolcpus=[^ ]*'      # isolcpus=11
```

Pick the **highest-numbered** core so it's least likely to host boot/IRQ
defaults. Isolate only what you need (1 core for a single RT loop) — isolating
cores removes them from the general scheduler pool.

> ⚠️ Editing `extlinux.conf` wrong can make the Jetson unbootable. Keep the
> original `APPEND` line as a second `LABEL` entry so you can fall back. Do this
> step with physical/console access, not over a flaky SSH link.

## C. Per-run (the binary) — no sudo

After the one-time grant (privilege-model section above), run pinned to the
isolated core with a high RT priority — **as a normal user, no sudo**:

```sh
./benchmark_grav_comp --sim --urdf ../models/gen3_7dof.urdf --ee-frame end_effector_link \
  --rate 1000 --cpu 11 --rt-priority 80 --pacing sleepspin --duration 60
```

The driver sets `SCHED_FIFO`, `mlockall`, affinity, and pins `/dev/cpu_dma_latency`
to 0 µs itself (the last one suppresses deep C-states for our process — the same
trick cyclictest uses — so we don't depend on the system-wide cpuidle disable in
§A). Confirm in the final `introspect()` report:
- `policy: FIFO`, the expected `priority`/`cpu`
- `majflt+=0` (proves `mlockall` locked memory)
- `cpu_dma_latency: pinned@0us` (deep idle suppressed for our process)
- low **involuntary context-switch** count — a non-zero count means something
  still preempted the RT thread; revisit isolation (§B).

On the real arm, every `exchange()` also waits on the KORTEX SDK's UDP receive
thread, which reads the reply off the socket. The SDK starts it as a normal
thread on any core, where other load can preempt it and delay replies. Pass
`KortexTransport` an `rx_priority` one below the executor's priority and
`rx_cpu` equal to its core (the apps do this from `--rt-priority`/`--cpu`). It
yields to the RT loop and runs while the loop is blocked, either waiting for the
reply or sleeping between cycles. At the default `--rt-priority 80` it also sits
above the NIC IRQ threads (FIFO 50). Only this one SDK thread is raised; the TCP
receive and session keepalive threads stay normal. `connect()` prints the outcome
to stderr. Confirm with:

```sh
ps -eLo tid,cls,rtprio,psr,comm | grep FF   # RT loop and UDP receive on core 11; sampler (rtprio 5) elsewhere
```

The `Supervisor`'s sampler thread is the third thread that needs a priority. It
evaluates the planned trajectory and integrates velocity and twist streams, and
hands the active mode one target per millisecond. It runs on the shared cores.
As a normal thread it competes with everything else on the host, and each tick
it loses is a target held too long: the mode's rate limiter brakes the arm and
then lets it catch up, which shows as rough motion. `Supervisor::start()` raises
it to `SCHED_FIFO` `SupervisorConfig::sampler_priority` (default 5) and prints
the outcome to stderr. The same `ps` line shows it at `rtprio` 5 on a core
other than 11. Three things keep that priority contained:

- **Off the RT core.** The RT loop's core (`RtConfig::cpu`) is taken out of the
  sampler's affinity whatever mask it inherited, so it never queues behind the
  RT loop even without `isolcpus` or under `taskset`. If that core is the only
  one it may use, the sampler stays a normal thread and stderr says why.
- **No inherited FIFO.** The sampler runs backend callbacks (action feedback,
  goal results). It is raised with `SCHED_RESET_ON_FORK`, so any thread created
  from inside one starts as a normal thread.
- **No priority inversion.** Every `Supervisor` lock the sampler shares with the
  pump and the backend threads is a `PiMutex`: a normal thread preempted while
  holding one runs at the sampler's priority until it lets go. Locks inside
  the backend (ROS, DDS) are outside the driver and keep their own behaviour.

Measured on a Jetson AGX Orin at 57–67% CPU, through microwave open and close
motions on the real arm:

| Sampler thread | Waiting to run | Ticks per second | Stalls over 5 ms, per second of motion | Longest stall |
|---|---|---|---|---|
| Normal | 92–136 ms/s | 847–886 | 4.0 | 15.0 ms |
| `SCHED_FIFO` 5 | 0 ms/s | 963–1,020 | 0 | 2.2 ms |

A stall is a jump in the trajectory clock between two consecutive action
feedback messages, which the sampler publishes once per tick. The RT loop's
late-cycle count was the same in both runs.

## D. Validate — measure, don't assume

Install the standard RT latency probe and get a number:

```sh
sudo apt install rt-tests
sudo cyclictest -m -S -p 90 -i 1000 -d 0 -D 60     # all cores
# Target the ISOLATED core — must use taskset, NOT -a (see gotcha below):
sudo taskset -c 11 cyclictest -m -t1 -p 90 -i 1000 -D 60
```

> **Gotcha — isolated core + `cyclictest -a`:** `isolcpus=11` removes core 11 from
> the *default* affinity mask (a normal process shows `Cpus_allowed_list: 0-10` —
> this is the fence working). `cyclictest -a 11` (V2.20) intersects `-a 11` with
> that inherited `0-10` mask, gets nothing, and dies with `WARN: Couldn't
> setaffinity ... Invalid argument` / `FATAL: No allowable cpus to run on`.
> **Use `taskset -c 11 cyclictest -t1 …`** instead — it sets the mask explicitly.
> The driver is unaffected: `--cpu 11` calls `sched_setaffinity` explicitly.

Read the **Max** latency — that's the worst-case wake delay, the number that
matters for a hard 1 kHz deadline. As a sense of the achievable improvement on a
tuned Jetson AGX Orin: an untuned box can show a worst case in the tens of µs
that climbs under load, while tuning + isolating a core brings it into the
single-digit µs range *and holds there under heavy load* — because nothing else
can schedule onto the isolated core. Record your own baseline and keep it with
your test notes.

`cyclictest` validates the platform independent of our code. Then cross-check
with the driver's own `--pacing sleepspin` vs `--pacing nanosleep` cycle-time
histograms over a 60 s run — they should agree on the order of magnitude.

## E. Persistence (optional)

Section A resets on reboot. To make it stick, install a oneshot systemd unit
that runs `rt_setup.sh` at boot (after `jetson_clocks`’ own service). One ships
as `rammp-deployments/scripts/rt-setup.service`; copy it to `/etc/systemd/system/` and
point `ExecStart` at your checkout:

```ini
[Unit]
Description=RAMMP real-time host tunings
After=nvpmodel.service jetson_clocks.service

[Service]
Type=oneshot
ExecStart=/home/<user>/rammp-deployments/scripts/rt_setup.sh 11

[Install]
WantedBy=multi-user.target
```

`sudo systemctl enable rt-setup.service`. (Section B is already persistent — it's
in the bootloader config.)

---

## Quick order of operations

1. `sudo rammp-deployments/scripts/rt_grant_once.sh` — one-time: lets the driver use FIFO / mlock
   / cpu_dma_latency **without sudo** (survives rebuilds). Log out + back in.
2. `sudo rammp-deployments/scripts/rt_setup.sh 11` — system-global runtime tunings (governor,
   clocks, C-states, throttling). Re-run after reboot, or enable the systemd unit.
3. Edit `extlinux.conf` → `isolcpus=11 nohz_full=11 rcu_nocbs=11` → reboot.
4. `sudo taskset -c 11 cyclictest -m -t1 -p 90 -i 1000 -D 1h` → record
   max-latency baseline.
5. Run the driver (NO sudo) `--cpu 11 --rt-priority 80`; confirm `policy: FIFO`,
   `cpu_dma_latency: pinned@0us`, `majflt+=0`, zero overruns, low involuntary
   context switches.

Steps 2–4 are system/boot-global (governor, isolation) and improve the tail,
especially under load. Step 1 is the only one required for the driver to get
real RT, and it's a one-time grant — no per-run sudo.
