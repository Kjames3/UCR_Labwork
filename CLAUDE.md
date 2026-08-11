# CLAUDE.md

Guidance for Claude Code (claude.ai/code) when working in this repository.

## Two robot configurations live in this workspace — know which one you are in

This matters more than anything else in this file. Getting it wrong produces
confidently wrong answers about frames, offsets and which script to edit.

| | **Surgical arm** (active) | **Pen / writing** (historical) |
|---|---|---|
| Package | `src/Kinova_surgical_arm_UCR/surgical_arm_bringup` | `src/ros2_kortex/kortex_bringup` |
| Tool | `thesis_ee`, 1.567 kg | Robotiq 2F-140 gripping a pen |
| TCP | `assembly_tip` (`-0.027 0 -0.414` from `bracelet_link`) | `pen_tip` |
| Scripts | `insertion.py`, `impedance.py`, `insert_to_container.py` | `trace_circle.py`, `test_pen_tip_offset.py` |
| Status | **all current work** | dormant |

**The pen was removed permanently on 2026-07-29 and will not be reattached.**
Do not add a 0.255 m `pen_tip` offset to new work and do not flag
`end_effector_link` vs `pen_tip` mismatches as a safety issue. The `thesis_ee`
xacro does declare a `pen_tip` link, but the surgical flow never references it.

Everything in the "Pen / writing configuration" section near the bottom is kept
for reference only.

## Machines

Work is split across two machines and this trips people up constantly.

- **Laptop** (here) — all editing. Cannot run live ROS inside the Claude Code
  sandbox: each process gets its own network namespace, so DDS discovery fails
  even between two background jobs in the same command. Anything needing live
  ROS must be run by the user in a real terminal, or validated offline.
- **REAL-1** — `kinova@10.12.140.145`, passwordless SSH. The arm is cabled here
  and **the robot only ever executes here.**
- **The arm itself** — `192.168.1.10`. The laptop's Ethernet needs a static IP
  in `192.168.1.x/24` or nothing connects (`ping 192.168.1.10` before any
  session). `ROS_DOMAIN_ID=42`.

### REAL-1 has two workspaces and they are NOT interchangeable

```
~/workspace/ros2_kortex_ws   # source tree. NO install/ — never source this one
~/ros2_kortex_ws             # built colcon workspace — this is the one you source
```

**Canonical paths — do not go hunting for these.** Verified on REAL-1
2026-08-11. A session audit found 49 commands spent on `find`/`ls` just
rediscovering them.

```
SRC   = /home/kinova/workspace/ros2_kortex_ws/src/Kinova_surgical_arm_UCR/surgical_arm_bringup/scripts
BUILT = /home/kinova/ros2_kortex_ws/src/Kinova_surgical_arm_UCR/surgical_arm_bringup/scripts
VENV  = /home/kinova/.venvs/kortex_impedance/bin/python
```

| Script | SRC | BUILT |
|---|---|---|
| `impedance.py` | **yes** | no |
| `control_barrier.py` | **yes** | no |
| `validate_table_barrier.py` | **yes** | no |
| `gamepad_teleop.py` | no | **yes** |
| `insertion.py` | yes | yes |
| `insert_to_container.py` | yes | yes |
| `kortex_utils.py` | yes | yes |
| `curobo_planner_server.py` | yes | yes |

`analyze_tracking.py` is **laptop-side only** — it is on neither machine;
`/pull-run` runs it locally against pulled CSVs.

### Use `~/bin/rrun` for remote commands

Installed on REAL-1 2026-08-11. It sources the built workspace, sets
`RMW_IMPLEMENTATION` and `ROS_DOMAIN_ID`, and `cd`s to the right place, so
remote commands stop re-deriving that preamble (the audit found 88 ad-hoc
`source` lines and 50 ad-hoc env exports across 164 remote calls).

```bash
~/bin/rrun ros2 topic list                         # built ws, domain 42
~/bin/rrun --domain 0 ros2 topic list              # cameras publish on domain 0
~/bin/rrun -s python3 -m py_compile impedance.py   # cwd = SRC
~/bin/rrun -v impedance.py --help                  # venv python, cwd = SRC
~/bin/rrun --env                                   # print resolved env, run nothing
```

Call it by **absolute path** — `ssh host 'cmd'` is a non-login shell, so `~/bin`
is not on `PATH`. `ROS_DOMAIN_ID` is *not* set in REAL-1's `.bashrc` (only
`RMW_IMPLEMENTATION` is), which is why it must be set explicitly every time.

The venv python needs the built workspace sourced to find `urdf_parser_py`
(`rrun -v` does this for you):

```bash
source /home/kinova/ros2_kortex_ws/install/setup.bash
/home/kinova/.venvs/kortex_impedance/bin/python <script>
```

That venv exists because `kortex_api` 2.6.0 pins protobuf 3.5.1, which breaks
Python 3.10 and would shadow the system protobuf, breaking colcon and torch.
Never install `kortex_api` globally.

## Skills for the common loops

- **`/pull-run`** — the user ran something on REAL-1; find which logs are new,
  archive them durably to `~/robot-logs/`, analyse with `analyze_tracking.py`.
  **REAL-1 `/tmp` is volatile**: it has lost logs to reboot *and* to filename
  reuse (the 2026-08-05 `imp_hold_baseline` was overwritten by a shorter
  2026-08-06 run of the same name). Pull the same day, always.
- **`/sync-real1`** — push edited scripts to REAL-1 with backup, checksum
  verification and offline validation. Also `diff` to see what drifted.
  **Prefer this over hand-rolled `scp` + `md5sum`** — the audit found 60 manual
  `md5sum` calls against only 7 skill invocations.
- **`/dream`** — nightly memory review, 03:00 timer.

Note `mcp__kinova_tools__sync_workspace` does **not** sync anything despite the
name; it only returns git status.

## Build

```bash
# Full workspace build (RAM-constrained — sequential, 2 compiler threads)
colcon build --executor sequential --symlink-install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_BUILD_PARALLEL_LEVEL=2

# Rebuild a single package
colcon build --executor sequential --cmake-args -DCMAKE_BUILD_PARALLEL_LEVEL=2 \
  --packages-select <package_name>

source install/setup.bash   # after every build
```

`--symlink-install` means Python and YAML/xacro changes take effect without a
rebuild; C++ always needs one.

## Repository layout

The workspace repo is on branch `feature/curobo-planner`. **The surgical arm
code lives in a nested repo**, `src/Kinova_surgical_arm_UCR`
(remote `Kjames3/Kinova_surgical_arm_UCR`), which is **trunk-based on `main`
with active uncommitted WIP — do not create branches there**, because checkout
deletes its untracked files.

Normal path for a durable change: edit on laptop → commit+push in the subrepo →
`git pull` on REAL-1. `/sync-real1` is for fast iteration, not a substitute.

## The surgical arm

### insertion / insert_to_container

`insert_to_container.py` exists in **three** packages and they diverge. Use
`surgical_arm_bringup/scripts/` — the 45° angled-insert version (`_tilt_quaternion`,
Pilz CIRC rotate-about-tip then angled LIN descent). The `kortex_bringup` copy is
an old straight-down version; the `thesis_robot` copy is unused.

```bash
ros2 run surgical_arm_bringup insert_to_container.py --ros-args \
  -p real_robot:=true -p execute_motion:=true \
  -p target_x:=<X> -p target_y:=<Y> \
  -p insertion_angle_deg:=45.0 -p target_depth_mm:=30.0
```

`execute_motion:=false` (the default) is a dry run. Container inner radius is
42 mm; at 45° the assembly clears the wall to ~39 mm, so keep
`target_depth_mm` ≤ 39. Requires `move_group` running.

`vertical_quat_{x,y,z,w}` must be **measured** by jogging to tool-down and
reading `tf2_echo world bracelet_link` — not guessed.

### impedance.py

Impedance control bypasses ROS entirely and talks to the arm via the Kortex API
in `LOW_LEVEL_SERVOING` + per-actuator TORQUE mode. It must: the `kortex_driver`
hardware interface in this workspace does **not** support the effort command
interface — it skips EFFORT in `prepare_command_mode_switch` and only ever sends
actuator *position*, so a `JointGroupEffortController` would be silently ignored.

```bash
# stop robot.launch.py first — low-level servoing is exclusive
~/.venvs/kortex_impedance/bin/python impedance.py --robot-ip 192.168.1.10
```

**Operational safety — read before any remote invocation:**

- Any run **without** `--duration` or `--validate-gravity` engages torque after
  the countdown and runs until Ctrl-C. Over SSH this has hung, and an
  ssh-timeout SIGHUP skips the `finally` that restores position mode.
- Robot-side verification is `--help`, `py_compile` and argparse-reject tests
  **only**. Never let a check fall through to a bare run.
- Stop a running loop with `kill -INT <pid>`. Never SIGKILL/SIGHUP.
- Verify safe state: `base.GetServoingMode()` == SINGLE_LEVEL and every
  `ac.GetControlMode(dev)` == POSITION.

**Current accuracy status** (insertion gate is 3 mm / 2° at the tool tip):

- Static hold (`hold-ee`) **passes** — 0.5 mm at the tip. But convergence is
  slow, τ ≈ 19.5 s, because the `--gravity-trim` integral is absorbing the
  ~30% KDL gravity underestimate at joint 4.
- Moving setpoint (`track`) **fails** — 66–92 mm at the tip. Two root causes,
  both confirmed on hardware:
  1. **Gravity-trim windup against a stale posture reference.** The trim
     integrates `(q0 − q)`, and track mode builds no ReanchorController, so
     `q_ref` stays `q0` all run — it reads intended task motion as error. Joint
     2's trim pins at its anti-windup clamp for >50% of every track run. Fix is
     to integrate the *task*-space error instead.
  2. **The model has the wrong end effector.** It defaults to a 2F-85 URDF with
     the chain ending at the wrist flange, so the real 1.567 kg `thesis_ee` is
     invisible — ~6 Nm of unmodelled wrist moment. Repointing the URDF alone is
     not enough: `thesis_ee` is a fixed **side branch** off `end_effector_link`
     and KDL chains only include on-path links, so its mass must also be lumped
     into an on-path link.

**Always score at the tool tip, not the flange.** Over the 415 mm lever, 1° is
7 mm — flange numbers have already misranked runs (`notrim` scored best at the
flange, worst at the tip).

Until tool-tip motion error is under ~3 mm, impedance **cannot** drive the
insertion descent.

### Table avoidance (control_barrier.py)

Two deliberately separate layers, and the distinction is load-bearing:

- **Virtual wall** — a real spring-damper repulsion in a standoff band. This is
  the only thing the operator *feels*.
- **HOCBF** — a constraint on joint acceleration. Guarantees non-penetration but
  exerts **no restoring force**; at the boundary it only forbids further
  downward acceleration. Never expect the CBF alone to feel like resistance.

Guards 6 links by default. `dJ` is exact via KDL `ChainJntToJacDotSolver`. The
QP is an **exact dual active-set** solve — never put an iterative solver (osqp
etc.) on this path, because variable iteration count means 1 kHz cycle jitter,
and under-convergence makes the correction too *weak*, which is the unsafe
direction.

**The margin is thin.** With the Coriolis-corrected plant, a 90 N push has
CBF-only *penetrating* 1.1 mm; only CBF+wall holds, at −0.3 mm. The wall is not
decoration. Do not run `--table-standoff 0`.

Tune with `--table-stiffness` / `--table-standoff`, not by editing source. Table
surface is z ≈ −0.03 in base frame. `validate_table_barrier.py` re-checks all of
this offline with no robot.

### gamepad_teleop.py

Drives the arm from a gamepad over the Kortex high-level API, bypassing ROS.
Built to diagnose why the controller plugged into the arm's base does nothing —
**verdict: the arm is fine**, so the fault is the base USB port or the Web App
controller binding at `https://192.168.1.10`.

On REAL-1 this script lives **only in the built workspace**
(`~/ros2_kortex_ws/...`), not in the source tree — see the canonical-paths
table above.

Split operation is required (pad is on the laptop, arm is on REAL-1; SSH
forwards a terminal, not a device):

```bash
# laptop
python3 gamepad_teleop.py --serve-input --input-port 9130
# then, in an SSH *reverse* tunnel: ssh -R 9130:localhost:9130 kinova@10.12.140.145
python3 gamepad_teleop.py --input-net 9130
```

Two gotchas that cost real time: the F710's rear switch on **D** enumerates as a
RumblePad with a dangerously different layout (the script auto-detects and ships
both profiles); and sticks/triggers are gated behind the **deadman (RB, held)** —
"sticks dead, buttons work" is a released deadman, not a mapping bug. Dump raw
`/dev/input/js0` events before theorising.

### cuRobo planner

Replacing MoveIt/Pilz in `insertion.py`. The ROS node (system Python) cannot
import cuRobo (conda env, different torch/CUDA), so a **sidecar server** runs in
the conda env and answers plan requests over a Unix socket (length-prefixed
JSON); the client returns a `moveit_msgs/RobotTrajectory` fed to the existing
`_execute_fjt` unchanged, and soft-fails to Pilz when the sidecar is down.

M0 and M1 are done (FK/IK validated offline). M2+ — wiring
`planner_backend: pilz|curobo` into `insertion.py` — is not started.

**`~/activate_curobo.sh` is on the LAPTOP, not REAL-1** (verified 2026-08-11:
absent on REAL-1, whose only conda env is `graspnet`). So cuRobo work is
laptop-side for now; the sidecar is not yet runnable on the robot machine.
Plan doc: `docs/curobo_integration_plan.md`; env installer:
`setup_curobo_env.sh`.

## Key TF frames

```
world → base_link → joint_1…joint_7 → bracelet_link → end_effector_link → assembly_tip
```

`assembly_tip` is `xyz="-0.027 0 -0.414"` from `bracelet_link`. Note
`end_effector_link` is **off-path** for the surgical URDF's tip chain.

MoveIt error codes (Humble numbering) are in `kortex_utils.MOVEIT_ERROR_CODES`:
−1 PLANNING_FAILED, −4 CONTROL_FAILED, −31 NO_IK_SOLUTION.

## Known issues

**depthai `PresetMode`** — if `depthai_ros_driver` fails with `'DEFAULT' is not a
member of PresetMode`, edit
`src/depthai-ros/depthai_ros_driver/src/param_handlers/stereo_param_handler.cpp`
to keep only `HIGH_ACCURACY` and `HIGH_DENSITY` in `depthPresetMap`, then
rebuild that package alone.

**Controller spawner on the laptop workspace** — `use_fake_hardware:=true
robot.launch.py` brings up hardware and move_group, but all controller spawners
die with `module 'controller_manager.spawner' has no attribute 'main'`
(controller-manager 2.53.0), so `/joint_states` is never published. Blocks
fake-hardware bringup.

**Phase 0 FJT error −4** — joint_3 home sits at ±π and the 2π seam trips a
tolerance abort. Fix is to erase the path tolerance on continuous joints.

---

## Pen / writing configuration (historical — pen removed 2026-07-29)

Kept for reference. Do not apply to surgical-arm work.

`pen_tip` was a fixed virtual TCP 0.255 m along `end_effector_link` −Y, declared
in `kortex_description/grippers/robotiq_2f_140/urdf/robotiq_2f_140_macro.xacro`
(gripper finger pad at closure ≈ 0.185 m + 70 mm pen extension). Pen-vertical
quaternion (world → `end_effector_link`) ≈ `(0.5, 0.5, 0.5, 0.5)`.

`kortex_bringup/scripts/trace_circle.py` drew a circle in four phases:
auto-level (Pilz PTP → OMPL fallback), descend and circle (both
`compute_cartesian_path` targeting `pen_tip`), then return (OMPL with
midpoint-centred joint constraints). Pilz PTP goals had to target
`end_effector_link`, not `pen_tip`. `circle_z` / `ready_z` were *relative*
offsets from the startup pen_tip Z, not absolute.

`setup_planning_scene.py` publishes `table` (box at z = −0.03) and `pole`
(cylinder) collision objects, and must run after bringup — MoveIt does not
persist the scene across restarts. This script is still useful for the surgical
arm.
