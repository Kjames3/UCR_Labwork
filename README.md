# ROS 2 Kortex Workspace — Quick Reference

Kinova Gen3 7-DOF arm + Robotiq 2F-140 gripper with a `pen_tip` virtual IK endpoint.

---

## First-time setup (clone → build → run)

Do this once on a fresh machine. Assumes **ROS 2 Humble** is already installed.

### 1. Clone the repository

```bash
git clone <repo-url> ~/workspace/ros2_kortex_ws
cd ~/workspace/ros2_kortex_ws
```

### 2. Install all dependencies

```bash
bash install_dependencies.sh
```

This single script handles everything in order:
- Installs `pip3` if it is missing
- Installs all required `apt` packages (MoveIt, RViz, ros2_control, vision libs, GStreamer, etc.)
- Initialises `rosdep` and runs `rosdep install` for all workspace packages
- Installs required Python packages via `pip3` (`transforms3d`, `open3d`, `ultralytics`, `numpy`)

### 3. Build the workspace

```bash
cd ~/workspace/ros2_kortex_ws
colcon build --executor sequential --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_BUILD_PARALLEL_LEVEL=2
```

The `--symlink-install` flag means most Python/config changes take effect immediately without a rebuild.

> **Low-RAM machines (16 GB or less):** This workspace contains heavy C++ packages (`depthai`, `ros2_kortex`, `robotiq`) that can push RAM usage to 14–16 GB during compilation. Without precautions the build will freeze late in the process and the system may auto-restart.
>
> The flags above address this:
> - `--executor sequential` — builds one package at a time instead of in parallel, dramatically reducing peak RAM usage
> - `-DCMAKE_BUILD_PARALLEL_LEVEL=2` — limits compiler/linker threads within each package (reduce to `1` if it still freezes)
>
> Additionally, increase your swap space to at least 16 GB before building:
> ```bash
> sudo swapoff -a
> sudo fallocate -l 16G /swapfile
> sudo chmod 600 /swapfile
> sudo mkswap /swapfile
> sudo swapon /swapfile
> # Make permanent:
> echo '/swapfile none swap sw 0 0' | sudo tee -a /etc/fstab
> ```
> Also close other applications (browsers, IDEs) before starting the build to free as much RAM as possible.

### 4. Source the workspace

```bash
source install/setup.bash
```

Add this line to `~/.bashrc` to avoid running it manually every session:

```bash
echo "source ~/workspace/ros2_kortex_ws/install/setup.bash" >> ~/.bashrc
```

---

## Prerequisites (every new terminal)

```bash
cd ~/workspace/ros2_kortex_ws
source install/setup.bash
```

You must run this in **every terminal** before any `ros2` command, otherwise packages will not be found.

---

## Running with the physical robot

### Terminal 1 — Launch the robot + MoveIt

```bash
ros2 launch kinova_gen3_7dof_robotiq_2f_140_moveit_config robot.launch.py robot_ip:=192.168.1.10 use_fake_hardware:=false
```

**What it does:**
- Connects to the physical arm at `192.168.1.10` over Ethernet
- Starts `ros2_control` which reads joint states and sends position commands to the arm
- Loads the full URDF (arm + Robotiq 2F-140 + `pen_tip` virtual link) into `robot_state_publisher`, which broadcasts all TF frames
- Activates the joint trajectory controller, gripper controller, and fault controller
- Starts MoveIt `move_group`, which provides the `/move_action` planning server
- Opens RViz with the MoveIt motion planning panel

Wait until you see the RViz window and no error messages before running Terminal 2.

> **Tip:** Replace `192.168.1.10` with your robot's actual IP if it differs.  
> To find it: `ip route show` — the arm will be on the same subnet as your Ethernet interface.

---

### Terminal 2 — Add table collision object (once per session)

```bash
ros2 run kortex_bringup setup_planning_scene.py
```

Confirm the table appears as a flat grey box in RViz before doing any motion planning.
MoveIt will now avoid trajectories that pass through the table.

### Terminal 3 — Verify pen_tip IK offset

```bash
ros2 run kortex_bringup test_pen_tip_offset.py
```

**What it does:**
Runs three checks and prints the results:

| Check | What is verified |
|-------|-----------------|
| **[1] Static TF** | `pen_tip` is exactly −0.255 m along `end_effector_link` X — confirms the URDF change is live |
| **[2] Current pose** | Prints `pen_tip` XYZ position in `world` frame at the arm's current joint state |
| **[3] Cartesian plan** | Asks MoveIt to plan a tip-down move to `(x=0.4, y=0.0, z=0.25)` m — no motion executed by default |

Expected output when everything is correct:
```
[PASS] pen_tip X offset = -0.2550 m  (expected -0.255 m)
[PASS] Plan succeeded.
```

> **Axis:** The pen's long axis runs along the gripper's closing direction = `end_effector_link` ±X (not Z).  
> **Offset derivation:** grip-point depth (2F-140 finger pad at closure) ≈ 0.185 m + 70 mm pen extension = **0.255 m** on −X.  
> **"Pen vertical"** = `end_effector_link` +X pointing world −Z. Quaternion: RPY=[90°,0°,90°] = (0.5, 0.5, 0.5, 0.5).  
> Tune the `xyz="-0.255 0 0"` in `robotiq_2f_140_macro.xacro` if the physical tip is off.

**Optional — execute the plan (moves the arm!):**
```bash
ros2 run kortex_bringup test_pen_tip_offset.py --ros-args -p execute_motion:=true
```

**Optional — change the Cartesian target:**
```bash
ros2 run kortex_bringup test_pen_tip_offset.py --ros-args -p target_x:=0.5 -p target_y:=0.1 -p target_z:=0.25
```

### Terminal 4 — Trace a circle (pen-vertical constraint)

```bash
ros2 run kortex_bringup trace_circle.py
```

Computes a Cartesian circle path (default 5 cm radius) centred on the pen tip's current position.  
The pen remains **vertical throughout** — roll and pitch are locked to within ~3°, yaw is free.

**What it does:**
1. Reads current `pen_tip` position from TF (this becomes the circle centre)
2. Generates 33 equally-spaced waypoints around a circle at the same Z height
3. Calls MoveIt's `compute_cartesian_path` to produce a dense, smooth trajectory
4. Prints the plan fraction achieved (1.0 = full circle reachable)
5. Does **not** move by default — add `execute_motion:=true` to run

**Options:**
```bash
# Larger radius
ros2 run kortex_bringup trace_circle.py --ros-args -p radius:=0.08

# Lift pen 2 cm above surface (safer first test)
ros2 run kortex_bringup trace_circle.py --ros-args -p z_offset:=0.02

# Execute (MOVES THE ARM)
ros2 run kortex_bringup trace_circle.py --ros-args -p execute_motion:=true

# Slower speed
ros2 run kortex_bringup trace_circle.py --ros-args -p max_velocity_scaling:=0.05
```

> If the plan fraction is < 1.0, reduce `radius` or move the arm to a more central pose over the work surface.

---

## Verification sequence (after any URDF change)

Run these steps to confirm the pen_tip offset and orientation are correct before running motion scripts.

**1. Confirm pen_tip axis and sign**
```bash
ros2 run tf2_ros tf2_echo end_effector_link pen_tip
```
The translation should show `x: -0.255  y: ~0  z: ~0`. If the nonzero component is on a different axis or has the wrong sign, update `xyz` in `robotiq_2f_140_macro.xacro` accordingly.

**2. Confirm pen_tip world position**

Put the arm in the pen-vertical pose, then:
```bash
ros2 run tf2_ros tf2_echo world pen_tip
```
The Z component should be close to `circle_z` (table height + clearance), and X/Y should match the pen tip's physical location on the desk.

**3. Confirm pen_down quaternion**

With the arm in pen-vertical pose:
```bash
ros2 run tf2_ros tf2_echo world end_effector_link
```
The rotation should be close to `(x=0.5, y=0.5, z=0.5, w=0.5)`. If it differs, update the `pen_down_q*` defaults in both scripts.

**4. Run the static TF check**
```bash
ros2 run kortex_bringup test_pen_tip_offset.py
```
All three checks should pass before running `trace_circle.py`.

> **World frame note:** If you see `Invalid frame ID "world"` in logs, your setup may publish `base_link` as the fixed frame instead of `world`. Change `world_frame:=base_link` in script parameters if needed:
> ```bash
> ros2 run kortex_bringup test_pen_tip_offset.py --ros-args -p world_frame:=base_link
> ```

---

## Running in simulation (no physical robot)

Use this when the robot is unavailable. Behaviour is identical but commands go to a software mock.

### Terminal 1 — Launch with fake hardware

```bash
ros2 launch kinova_gen3_7dof_robotiq_2f_140_moveit_config robot.launch.py robot_ip:=192.168.1.10 use_fake_hardware:=true
```

**What it does:** Same as the real-robot launch except joint commands are mirrored back as joint states internally — no physical connection is made. Useful for verifying TF frames, planning, and URDF changes without the arm present.

### Terminal 2 — same as above

```bash
ros2 run kortex_bringup test_pen_tip_offset.py
```

---

## Tuning the pen_tip offset

If the physical pen tip is not where the robot thinks it is:

1. Measure the true distance from the gripper face (`end_effector_link`) to the pen tip along the Z axis
2. Edit the offset in:
   ```
   src/ros2_kortex/kortex_description/grippers/robotiq_2f_140/urdf/robotiq_2f_140_macro.xacro
   ```
   Find the line:
   ```xml
   <origin xyz="0 0 0.125" rpy="0 0 0"/>
   ```
   and change `0.125` to your measured value (in metres).

3. No rebuild needed (install uses symlinks) — just relaunch Terminal 1 and rerun the test.

| Observation | Fix |
|-------------|-----|
| Pen tip consistently SHORT of target | Increase the Z offset (e.g. `0.210` → `0.220`) |
| Pen tip consistently PAST the target | Decrease the Z offset (e.g. `0.210` → `0.200`) |

---

## Build troubleshooting

### System freezes or auto-restarts during build

**Symptom:** Build gets stuck late in the process (e.g. 74/77 packages), no error is shown, and the computer freezes or reboots ~30 minutes later.

**Cause:** RAM exhaustion. Heavy C++ packages consume 14–16 GB during compilation. With insufficient swap, the kernel has nowhere to offload memory and the system hangs.

**Fix:**
1. Increase swap to 16 GB (see step 3 above)
2. Use the recommended build command with `--executor sequential` and `-DCMAKE_BUILD_PARALLEL_LEVEL=2`
3. Close browsers, IDEs, and other applications before building

---

### `depthai_ros_driver` fails: `DEFAULT/FACE/HIGH_DETAIL/ROBOTICS` not a member of `PresetMode`

**Symptom:**
```
error: 'DEFAULT' is not a member of 'dai::node::StereoDepth::PresetMode'
error: 'FACE' is not a member of 'dai::node::StereoDepth::PresetMode'
error: 'HIGH_DETAIL' is not a member of 'dai::node::StereoDepth::PresetMode'; did you mean 'HIGH_DENSITY'?
error: 'ROBOTICS' is not a member of 'dai::node::StereoDepth::PresetMode'
```

**Cause:** Version mismatch between `depthai-ros` and `depthai-core`. The `depthai-ros` package references `PresetMode` enum values that were added in a newer version of `depthai-core` than the one in this workspace. The installed `depthai-core` only defines `HIGH_ACCURACY` and `HIGH_DENSITY`.

**Fix:** Edit `src/depthai-ros/depthai_ros_driver/src/param_handlers/stereo_param_handler.cpp` and replace the `depthPresetMap` initialisation block (around line 14) so it only contains the two valid values:

```cpp
depthPresetMap = {{"HIGH_ACCURACY", dai::node::StereoDepth::PresetMode::HIGH_ACCURACY},
                  {"HIGH_DENSITY", dai::node::StereoDepth::PresetMode::HIGH_DENSITY}};
```

Remove the four lines referencing `DEFAULT`, `FACE`, `HIGH_DETAIL`, and `ROBOTICS`. Then rebuild just that package:

```bash
colcon build --executor sequential --cmake-args -DCMAKE_BUILD_PARALLEL_LEVEL=2 --packages-select depthai_ros_driver
```

---

## Package overview

| Package | Purpose |
|---------|---------|
| `kinova_gen3_7dof_robotiq_2f_140_moveit_config` | MoveIt config for Gen3 7-DOF + 2F-140; main launch lives here |
| `kortex_description` | URDF/xacro for arm and grippers; `pen_tip` link defined in `grippers/robotiq_2f_140/urdf/robotiq_2f_140_macro.xacro` |
| `kortex_bringup` | Launch files and utility scripts; `test_pen_tip_offset.py` lives here |
| `kortex_moveit_config` | Meta-package containing `kortex_moveit.launch.py` (needs separate build) |
