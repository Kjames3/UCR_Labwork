import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import String
from geometry_msgs.msg import PointStamped
from cv_bridge import CvBridge
import json
import numpy as np

class Depth3DNode(Node):
    def __init__(self):
        super().__init__("depth_3d_node")
        self.bridge = CvBridge()
        self.depth_image = None
        # Camera intrinsics for OAK-D Pro Wide at 1280x720
        # fx, fy, cx, cy
        self.fx = 882.0
        self.fy = 882.0
        self.cx = 640.0
        self.cy = 360.0
        self.depth_scale = 0.001  # mm to meters

        self.create_subscription(Image, "/global_camera/depth/image_raw", self.depth_cb, 10)
        self.create_subscription(String, "/detections", self.det_cb, 10)
        self.point_pub = self.create_publisher(PointStamped, "/bottle_position", 10)
        self.get_logger().info("Depth 3D node ready")

    def depth_cb(self, msg):
        self.depth_image = self.bridge.imgmsg_to_cv2(msg, "16UC1")

    def det_cb(self, msg):
        if self.depth_image is None:
            return
        detections = json.loads(msg.data)
        bottles = [d for d in detections if d["label"] == "bottle" and d["confidence"] > 0.7]
        if not bottles:
            return
        # Pick highest confidence bottle
        best = max(bottles, key=lambda d: d["confidence"])
        cx_px, cy_px = best["center"]

        # Scale pixel coords from 1280x720 to depth resolution 640x400
        depth_h, depth_w = self.depth_image.shape
        sx = depth_w / 1280.0
        sy = depth_h / 720.0
        dx = int(cx_px * sx)
        dy = int(cy_px * sy)

        # Sample depth in small region around center
        margin = 5
        region = self.depth_image[
            max(0, dy-margin):min(depth_h, dy+margin),
            max(0, dx-margin):min(depth_w, dx+margin)
        ]
        valid = region[region > 0]
        if len(valid) == 0:
            self.get_logger().warn("No valid depth at bottle center")
            return

        depth_mm = float(np.median(valid))
        depth_m  = depth_mm * self.depth_scale

        # Back-project to 3D using pinhole model
        X = (cx_px - self.cx) * depth_m / self.fx
        Y = (cy_px - self.cy) * depth_m / self.fy
        Z = depth_m

        pt = PointStamped()
        pt.header.stamp = self.get_clock().now().to_msg()
        pt.header.frame_id = "global_camera_link"
        pt.point.x = X
        pt.point.y = Y
        pt.point.z = Z

        self.point_pub.publish(pt)
        self.get_logger().info(f"Bottle 3D position: X={X:.3f} Y={Y:.3f} Z={Z:.3f} m")

def main():
    rclpy.init()
    node = Depth3DNode()
    rclpy.spin(node)

if __name__ == "__main__":
    main()
