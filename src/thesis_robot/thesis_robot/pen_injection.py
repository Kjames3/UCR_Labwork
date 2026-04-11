"""
pen_injection.py
================
Moves the Kinova Gen3 + Robotiq 2F-140 so the pen tip (virtual link
`pen_tip`) visits each injection target with the pen pointing straight
down.  This is a stand-in for the eventual syringe-injection workflow.

Key design decisions
--------------------
* The IK tip is `pen_tip` (set in gen3.srdf), so every goal pose is
  specified at the pen tip, not at the wrist.
* Orientation constraint: pen_tip +Z aligned with world -Z (pointing
  down).  Represented as a 180° rotation around the world X-axis:
      quaternion  x=1, y=0, z=0, w=0
  X/Y-axis tolerances are tight (0.05 rad ≈ 3°) so the pen stays
  vertical.  Z-axis (around the pen's own axis) is left free (π rad)
  because spinning the pen about its own axis does not matter.
* Approach height: 100 mm above each target before descending.

Tuning
------
* `PEN_TIP_OFFSET` in the xacro is 0.190 m — adjust after verifying
  in simulation where the fingertip actually closes on the pen.
* `APPROACH_HEIGHT` can be raised to clear cup rims.
* `INJECTION_TARGETS` are in base_link frame; replace/extend as needed.
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from control_msgs.action import GripperCommand
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    BoundingVolume,
    Constraints,
    MotionPlanRequest,
    OrientationConstraint,
    PositionConstraint,
    WorkspaceParameters,
)
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import String

# ---------------------------------------------------------------------------
# Configuration
# ---------------------------------------------------------------------------

# Quaternion that orients pen_tip so its +Z points in world -Z (tip down).
# This is a 180° rotation around the world X-axis: q = (w=0, x=1, y=0, z=0).
PEN_DOWN_X = 1.0
PEN_DOWN_Y = 0.0
PEN_DOWN_Z = 0.0
PEN_DOWN_W = 0.0

# How far above each target to position the pen tip before descending.
APPROACH_HEIGHT = 0.10  # metres

# Gripper command positions (Robotiq 2F-140 range: 0.0 open → 0.8 closed).
# A pen is thin (~7 mm), so close almost fully.
GRIPPER_OPEN   = 0.14
GRIPPER_CLOSED = 0.02

# Injection targets: [x, y, z] of the pen tip in base_link frame (metres).
# z is the height at which the pen tip should be when injecting.
# Adjust these to the actual positions of your gel-pack cups.
INJECTION_TARGETS = [
    [0.45,  0.00, 0.05],   # cup 1
    [0.45,  0.10, 0.05],   # cup 2
    [0.45, -0.10, 0.05],   # cup 3
]

# MoveIt2 planning group and control link
PLANNING_GROUP = "manipulator"
CONTROL_LINK   = "pen_tip"

# ---------------------------------------------------------------------------
# Node
# ---------------------------------------------------------------------------

class PenInjection(Node):
    def __init__(self):
        super().__init__("pen_injection")
        self.move_client = ActionClient(self, MoveGroup, "/move_action")
        self.gripper_client = ActionClient(
            self, GripperCommand, "/robotiq_gripper_controller/gripper_cmd"
        )
        self.status_pub = self.create_publisher(String, "/injection_status", 10)
        self.get_logger().info("Waiting for MoveGroup action server …")
        self.move_client.wait_for_server()
        self.get_logger().info("PenInjection node ready.")

    # ------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------

    def _log(self, msg: str) -> None:
        s = String()
        s.data = msg
        self.status_pub.publish(s)
        self.get_logger().info(f"[STATUS] {msg}")

    def _gripper(self, position: float) -> None:
        goal = GripperCommand.Goal()
        goal.command.position   = position
        goal.command.max_effort = 50.0
        f = self.gripper_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, f, timeout_sec=5.0)
        rclpy.spin_until_future_complete(
            self, f.result().get_result_async(), timeout_sec=5.0
        )

    def _make_pose(self, x: float, y: float, z: float) -> PoseStamped:
        """Return a PoseStamped with pen-down orientation at (x, y, z)."""
        ps = PoseStamped()
        ps.header.frame_id  = "base_link"
        ps.pose.position.x  = x
        ps.pose.position.y  = y
        ps.pose.position.z  = z
        ps.pose.orientation.x = PEN_DOWN_X
        ps.pose.orientation.y = PEN_DOWN_Y
        ps.pose.orientation.z = PEN_DOWN_Z
        ps.pose.orientation.w = PEN_DOWN_W
        return ps

    def _move_to(self, pose_stamped: PoseStamped, label: str = "pose") -> bool:
        """
        Plan and execute a move to pose_stamped.

        Position constraint: pen_tip inside a 5 mm sphere at the target.
        Orientation constraint: pen_tip +Z = world -Z (vertical, tip down).
          - X/Y-axis tilt tolerance: 0.05 rad (~3°) — keeps pen vertical.
          - Z-axis tolerance: π rad — pen may spin about its own axis freely.
        """
        self._log(f"Planning → {label}")

        # ---- workspace bounds ----
        ws = WorkspaceParameters()
        ws.header.frame_id = "base_link"
        ws.min_corner.x = -1.0;  ws.min_corner.y = -1.0;  ws.min_corner.z = -0.1
        ws.max_corner.x =  1.0;  ws.max_corner.y =  1.0;  ws.max_corner.z =  1.5

        # ---- position constraint ----
        target_pos = pose_stamped.pose.position
        bv = BoundingVolume()
        sp = SolidPrimitive()
        sp.type       = SolidPrimitive.SPHERE
        sp.dimensions = [0.005]          # 5 mm tolerance sphere
        bv.primitives.append(sp)
        centre = Pose()
        centre.position      = target_pos
        centre.orientation.w = 1.0
        bv.primitive_poses.append(centre)

        pc = PositionConstraint()
        pc.header.frame_id   = "base_link"
        pc.link_name         = CONTROL_LINK
        pc.constraint_region = bv
        pc.weight            = 1.0

        # ---- orientation constraint — pen pointing straight down ----
        oc = OrientationConstraint()
        oc.header.frame_id          = "base_link"
        oc.link_name                = CONTROL_LINK
        oc.orientation              = pose_stamped.pose.orientation
        oc.absolute_x_axis_tolerance = 0.05        # ~3° tilt limit
        oc.absolute_y_axis_tolerance = 0.05        # ~3° tilt limit
        oc.absolute_z_axis_tolerance = math.pi     # free rotation about pen axis
        oc.weight                   = 1.0

        goal_constraints = Constraints()
        goal_constraints.position_constraints.append(pc)
        goal_constraints.orientation_constraints.append(oc)

        # ---- motion plan request ----
        req = MotionPlanRequest()
        req.group_name                      = PLANNING_GROUP
        req.num_planning_attempts           = 20
        req.allowed_planning_time           = 15.0
        req.max_velocity_scaling_factor     = 0.15
        req.max_acceleration_scaling_factor = 0.15
        req.workspace_parameters            = ws
        req.goal_constraints.append(goal_constraints)

        goal = MoveGroup.Goal()
        goal.request = req
        goal.planning_options.plan_only       = False
        goal.planning_options.replan          = True
        goal.planning_options.replan_attempts = 5

        f = self.move_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, f, timeout_sec=20.0)
        gh = f.result()
        if not gh.accepted:
            self.get_logger().error(f"Goal rejected: {label}")
            return False

        rf = gh.get_result_async()
        rclpy.spin_until_future_complete(self, rf, timeout_sec=40.0)
        ec = rf.result().result.error_code.val
        if ec != 1:
            self.get_logger().error(f"Motion failed ({label}), error_code={ec}")
            return False

        self._log(f"Reached {label}")
        return True

    # ------------------------------------------------------------------
    # Injection sequence
    # ------------------------------------------------------------------

    def inject_at(self, x: float, y: float, z: float) -> bool:
        """
        Full approach → inject → retract sequence for one target position.
        The pen tip visits (x, y, z+APPROACH_HEIGHT) first, then descends
        to (x, y, z) for injection, then retracts back up.
        """
        self._log(f"Injecting at pen_tip=({x:.3f}, {y:.3f}, {z:.3f}) m")

        if not self._move_to(self._make_pose(x, y, z + APPROACH_HEIGHT), "approach"):
            return False

        if not self._move_to(self._make_pose(x, y, z), "inject"):
            return False

        self._log("Injection done — retracting")

        if not self._move_to(self._make_pose(x, y, z + APPROACH_HEIGHT), "retract"):
            return False

        return True

    def run(self) -> None:
        """Close gripper on pen, then visit every injection target."""
        self._log("Closing gripper to grip pen")
        self._gripper(GRIPPER_CLOSED)

        for i, (x, y, z) in enumerate(INJECTION_TARGETS):
            self._log(f"--- Target {i + 1}/{len(INJECTION_TARGETS)} ---")
            if not self.inject_at(x, y, z):
                self.get_logger().error(f"Aborting: failed at target {i + 1}")
                return

        self._log("All injections complete.")


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------

def main(args=None):
    rclpy.init(args=args)
    node = PenInjection()
    node.run()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
