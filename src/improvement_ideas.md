# Improvement Ideas for Insertion Scripts
*Added on: 2026-06-15 at 01:43 AM*

## Performance & Efficiency
1. **Trajectory Post-Processing in Python**: The `_clamp_traj` and `_smooth_traj_velocities` methods iterate over dense trajectory points in pure Python. This is computationally expensive. Consider using MoveIt's built-in Time-Optimal Trajectory Generation (TOTG) or rewriting the smoothing logic in a C++ library that Python binds to.
2. **Code Duplication**: Both `insert_to_container.py` and `angled_insert.py` duplicate complex math (`_quat_multiply`, etc.) and trajectory validation methods. Extracting these into a shared library (e.g., `kortex_utils.py`) will improve maintainability and execution footprint.
3. **Plan Caching**: For repeated operations in a static environment, caching the OMPL PTP approach trajectory would eliminate the 15-way parallel planning overhead for every insertion.

## Accuracy
1. **Closed-Loop Vision via Fiducial Base**: The scripts currently rely on fixed world-frame coordinates (`target_x`, `target_y`). However, the `combine_cameras.py` script already implements a robust multi-camera ArUco detection system (using large 50mm markers). Since transparent containers are notoriously difficult for computer vision, the current approach of placing the container on a rigid base with 4 distinct ArUco markers is the ideal solution. 
   - **Next Step:** Update the insertion scripts (`insert_to_container.py` and `angled_insert.py`) to actively subscribe to the `/fused_marker_square_center` pose published by `combine_cameras.py`. This will allow the robot to dynamically set its `target_x` and `target_y` based on the real-time visual tracking of the base, entirely removing the need for hardcoded coordinates or physical jigs.
2. **TF Offset Calibration**: The script hardcodes tip offsets (`tip_ee_offset_z = -0.414`). Integrating an automatic tool-center-point (TCP) calibration routine or utilizing the existing `handeye_calibration_eye_in_hand.py` outputs would ensure the `assembly_tip` TF is exactly aligned with the physical hardware, reducing drift.

## Reliability
1. **Controller Tolerances**: The script bypasses MoveIt's `ExecuteTrajectory` and uses `FollowJointTrajectory` directly to avoid the `0.1 rad` path tolerance in `ros2_controllers.yaml`. It would be more robust to properly tune the tolerances in the controller YAML so MoveIt's pipeline can be used end-to-end safely.
2. **State Machine Integration**: Complex multi-phase logic (Approach -> Descend -> Hold -> Ascend) is currently imperative. Adopting `py_trees` or `smach` for behavior trees/state machines would make phase transitions, error handling, and recovery much more resilient.

---
*Added on: 2026-06-15 at 02:00 AM (Scheduled Review)*

## Advanced Architecture & Safety
1. **MoveIt Task Constructor (MTC)**: The scripts currently manage a complex sequence of phases (Approach -> Descend -> Hold -> Ascend) by chaining together individual planner calls (PTP, LIN, CIRC). Migrating this pipeline to **MoveIt Task Constructor (MTC)** would allow the entire sequence to be planned and validated as a single cohesive task before any execution begins, dramatically improving reliability and error handling.
2. **Dynamic Collision Scene**: In `angled_insert.py`, wall collision is calculated using custom Python math (`check_wall_clearance`). It would be much safer to dynamically add the container itself as a `CollisionObject` into the MoveIt Planning Scene. This allows MoveIt's native collision checkers (FCL) to guarantee collision-free paths for the arm links.
3. **Dynamic Parameter Reconfiguration**: The node reads parameters like `container_height` and `insert_depth` at startup. Implementing an `add_on_set_parameters_callback` would allow you to tune these parameters live via `ros2 param set` without needing to restart the node.

---
*Added on: 2026-06-15 at 03:00 AM (Scheduled Review)*

## Advanced Kinematics & Debugging
1. **Redundancy Resolution (Null-Space)**: In `angled_insert.py`, the script rotates the tool in a Cartesian arc (Pilz CIRC) to achieve a tilt. On a 7-DOF arm like the Gen3, purely Cartesian rotations near the container can cause wild wrist flips or hit joint limits. Implementing an advanced IK solver like **BioIK** with an "elbow-up" or "joint centering" objective function would keep the arm mathematically stable during steep insertion angles.
2. **MoveIt Error Code Mapping**: Currently, if execution fails, the scripts just log `error_code.val`. MoveIt's error codes are numeric (e.g., -1 is PlanningFailed, -4 is InvalidMotionPlan). Mapping these integers to their human-readable string equivalents in the logger will save hours of debugging time.
3. **Asyncio vs Threading**: The scripts currently mix `threading.Event` with `rclpy` MultiThreadedExecutors. Refactoring the node to use modern Python `asyncio` paired with `rclpy`'s async APIs would eliminate thread-locking risks and make the execution sequence much cleaner.

---
*Added on: 2026-06-15 at 04:00 AM (Scheduled Review)*

## Telemetry & Fine Control
1. **Automated Rosbag Recording**: When the insertion phase begins, automatically trigger a `rosbag2` recording (via python API or subprocess) of `/joint_states`, `/tf`, and the `/fused_marker_square_center` topics. This creates an "instant replay" of every insertion, making post-mortem analysis of failures or collisions trivial.
2. **Action Server Preemption**: The scripts expose an `InsertContainer` action server, but the physical robot must be instructed to halt immediately if a client cancels the goal mid-trajectory. Ensuring robust preemption logic that specifically issues a `Stop` command to the Kortex driver upon cancellation is a critical safety upgrade.
3. **Cartesian Velocity Streaming for Final Descent**: MoveIt is excellent for the gross approach, but for the final millimeter-level insertion, streaming raw Cartesian velocity commands (`Twist`) directly to the Kinova driver allows for much smoother, high-frequency micro-adjustments. This is especially useful if integrating the Force/Torque sensors for a compliant insertion.

---
*Added on: 2026-06-15 at 05:00 AM (Scheduled Review)*

## Compliance & Physical Modeling
1. **Cartesian Admittance (Force Control)**: Since the Kinova Gen3 has joint torque sensors, the insertion phase could switch to Cartesian Admittance mode. This "softens" the arm in the XY plane so that if the tool slightly grazes the edge of the glass container, the arm naturally yields and slides in, rather than pushing rigidly and potentially breaking the glass.
2. **URDF/Xacro Tool Modeling**: The script currently uses hardcoded math (e.g., `tip_ee_offset_z = -0.414`) to offset the tip from the wrist. It is much more robust to define the entire insertion tool in a dedicated `.xacro` file and attach it to the `end_effector_link` in the robot's URDF. This allows MoveIt and TF to natively handle the Tool Center Point (TCP) kinematics without any custom Python geometry.
3. **Tracking Error Monitoring**: During execution, the node could actively monitor the `/joint_trajectory_controller/state` topic. If the `error` between the `desired` and `actual` joint positions spikes suddenly, it indicates a physical collision. The script can use this spike to instantly abort the trajectory before the controller hits its hard tolerance limit.

---
*Added on: 2026-06-15 at 06:00 AM (Scheduled Review)*

## Deployment & Simulation
1. **ROS 2 Lifecycle Nodes**: The scripts currently use standard `Node` classes. Upgrading them to `LifecycleNode` would allow strict state transitions (Unconfigured -> Inactive -> Active). This prevents the script from prematurely trying to plan paths or read TF data before the camera nodes and controllers are fully online and calibrated.
2. **Isaac Sim / Gazebo Ignition Integration**: The scripts have `execute_motion` booleans for dry runs, but integrating a full digital twin in Isaac Sim or Gazebo would allow you to test the closed-loop vision and camera fusion logic virtually before ever risking the physical glass container.
3. **Decoupling Planning for CI/Unit Tests**: The path generation logic (e.g., `_build_pilz_ptp`) is tightly coupled to the ROS 2 node. Extracting this logic into a pure Python module would allow you to run blazing fast Unit Tests on your trajectory math in a CI pipeline (like GitHub Actions) without needing to spin up a live ROS graph.

---
*Added on: 2026-06-15 at 07:00 AM (Scheduled Review)*

## Continuous Control & DDS Tuning
1. **MoveIt Servo for Real-Time Tracking**: Currently, the scripts plan a static trajectory and execute it. Since `combine_cameras.py` publishes a dynamic `/fused_marker_square_center` topic, adopting **MoveIt Servo** would allow the arm to continuously track the container in real-time using Jacobian-based velocity commands, making the system immune to the container being moved *during* the descent.
2. **Trajectory Blending**: The current multi-phase approach (PTP -> LIN -> CIRC) uses rest-to-rest profiles (the arm comes to a complete stop between phases). Using MoveIt's trajectory blending or the Pilz `SequenceRequest` with blend radii would merge these discrete steps into one beautifully fluid, non-stop motion.
3. **DDS / QoS Optimization**: The camera fusion script highlights cross-RMW issues (CycloneDDS vs FastRTPS). For a production system streaming multiple high-res camera feeds and real-time arm commands, explicitly defining Quality of Service (QoS) profiles is crucial. E.g., setting camera image topics to `BEST_EFFORT` to prevent network buffer bloat, while keeping trajectory actions strictly `RELIABLE`.
