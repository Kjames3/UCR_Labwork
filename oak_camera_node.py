import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, PointCloud2, PointField, CameraInfo
from cv_bridge import CvBridge
import depthai as dai
import numpy as np


# Published stream geometry.
#   RGB : 1080p sensor with ISP scale 2/3 -> 1280x720 (16:9)
#   DEPTH: stereo output, aligned to the RGB socket.
#
# The depth output MUST keep the RGB aspect ratio.  StereoDepth.setDepthAlign(RGB)
# warps the disparity map into the colour camera's view, so the depth map's
# intrinsics are the *RGB* intrinsics scaled to the depth output size.  If the
# two aspect ratios disagree (the old 640x400 was 16:10 against a 16:9 colour
# image) that scaling is ill-defined and every reprojected point is skewed.
RGB_W, RGB_H = 1280, 720
DEPTH_W, DEPTH_H = 640, 360

# Fallback intrinsics, used only if the on-device EEPROM cannot be read.
# Derived from the nominal horizontal FOV rather than being a magic number:
#   fx = (w/2) / tan(hfov/2)
# This is the *Pro Wide* module (IMX378 behind the wide lens, ~95 deg HFOV) --
# do not substitute the ~69 deg figure quoted for the standard OAK-D, it is a
# different lens and would put fx out by ~60%.
_FALLBACK_HFOV_DEG = 95.0


class OakCameraNode(Node):
    def __init__(self):
        super().__init__("oak_camera_node")
        self.bridge = CvBridge()
        self.rgb_pub = self.create_publisher(Image, "/global_camera/color/image_raw", 10)
        self.depth_pub = self.create_publisher(Image, "/global_camera/depth/image_raw", 10)
        self.pc_pub = self.create_publisher(PointCloud2, "/global_camera/points", 10)

        # Colour and depth carry *different* intrinsics (different resolutions),
        # so they get their own CameraInfo topics.  Consumers doing solvePnP on
        # the colour image must subscribe to the colour topic -- pairing a
        # 1280x720 image with the depth topic's 640x360 K is a silent 2x scale
        # error in every pose it produces.
        self.color_info_pub = self.create_publisher(
            CameraInfo, "/global_camera/color/camera_info", 10)
        self.depth_info_pub = self.create_publisher(
            CameraInfo, "/global_camera/depth/camera_info", 10)

        # Populated from the device EEPROM once the pipeline is up.
        self.color_info = None
        self.depth_info = None
        self._depth_reproj = None  # cached (x_over_z, y_over_z) unprojection grid

        self.declare_parameter("pointcloud_stride", 2)
        self.declare_parameter("pointcloud_max_range_m", 3.0)
        self.pc_stride = max(1, int(self.get_parameter("pointcloud_stride").value))
        self.pc_max_range = float(self.get_parameter("pointcloud_max_range_m").value)

        self.get_logger().info("OAK-D Pro Wide started")
        self.run()

    # ── Intrinsics ──────────────────────────────────────────────────────────

    def _fallback_intrinsics(self, width, height):
        """Nominal pinhole model, used only when the EEPROM read fails."""
        f = (width / 2.0) / np.tan(np.deg2rad(_FALLBACK_HFOV_DEG) / 2.0)
        K = [f, 0.0, width / 2.0,
             0.0, f, height / 2.0,
             0.0, 0.0, 1.0]
        return K, [0.0] * 5, "plumb_bob"

    def _read_intrinsics(self, calib, socket, width, height):
        """Fetch factory intrinsics + distortion for `socket` at the given size.

        The OAK-D Pro *Wide* has enough radial distortion that the 5-term
        plumb_bob model does not fit it; depthai stores the full 14-term
        OpenCV vector, whose first 8 terms map exactly onto ROS's
        rational_polynomial [k1 k2 p1 p2 k3 k4 k5 k6].  We emit
        rational_polynomial whenever the higher-order terms are non-zero and
        fall back to plumb_bob otherwise.
        """
        try:
            K_rows = calib.getCameraIntrinsics(socket, width, height)
            K = [float(v) for row in K_rows for v in row]

            coeffs = [float(c) for c in calib.getDistortionCoefficients(socket)]
            if len(coeffs) >= 8 and any(abs(c) > 1e-12 for c in coeffs[5:8]):
                D, model = coeffs[:8], "rational_polynomial"
            else:
                D, model = (coeffs + [0.0] * 5)[:5], "plumb_bob"
            return K, D, model
        except Exception as exc:
            self.get_logger().error(
                f"Could not read EEPROM intrinsics for {socket} at "
                f"{width}x{height}: {exc}. Falling back to a nominal "
                f"{_FALLBACK_HFOV_DEG} deg pinhole model -- poses derived from "
                "this camera will be inaccurate.")
            return self._fallback_intrinsics(width, height)

    def _build_camera_info(self, frame_id, width, height, K, D, model):
        msg = CameraInfo()
        msg.header.frame_id = frame_id
        msg.width = width
        msg.height = height
        msg.k = K
        msg.d = D
        msg.distortion_model = model
        # No stereo rectification is applied to these streams, so R is identity
        # and P is K with a zero translation column.
        msg.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        msg.p = [K[0], K[1], K[2], 0.0,
                 K[3], K[4], K[5], 0.0,
                 K[6], K[7], K[8], 0.0]
        return msg

    def load_intrinsics(self, device):
        calib = device.readCalibration()

        # Depth is aligned to the RGB socket, so BOTH streams use the colour
        # camera's intrinsics -- just evaluated at their own resolutions.
        rgb_socket = dai.CameraBoardSocket.RGB

        K_c, D_c, m_c = self._read_intrinsics(calib, rgb_socket, RGB_W, RGB_H)
        K_d, D_d, m_d = self._read_intrinsics(calib, rgb_socket, DEPTH_W, DEPTH_H)

        self.color_info = self._build_camera_info(
            "global_camera_link", RGB_W, RGB_H, K_c, D_c, m_c)
        self.depth_info = self._build_camera_info(
            "global_camera_link", DEPTH_W, DEPTH_H, K_d, D_d, m_d)

        self.get_logger().info(
            f"Colour intrinsics {RGB_W}x{RGB_H}: fx={K_c[0]:.2f} fy={K_c[4]:.2f} "
            f"cx={K_c[2]:.2f} cy={K_c[5]:.2f} model={m_c} "
            f"D[{len(D_c)}]={[round(c, 5) for c in D_c]}")
        self.get_logger().info(
            f"Depth intrinsics  {DEPTH_W}x{DEPTH_H}: fx={K_d[0]:.2f} fy={K_d[4]:.2f} "
            f"cx={K_d[2]:.2f} cy={K_d[5]:.2f} model={m_d}")

        self._build_reprojection_grid(K_d)

    def _build_reprojection_grid(self, K):
        """Precompute per-pixel (X/Z, Y/Z) so the cloud is a pure multiply."""
        fx, fy, cx, cy = K[0], K[4], K[2], K[5]
        us = np.arange(0, DEPTH_W, self.pc_stride, dtype=np.float32)
        vs = np.arange(0, DEPTH_H, self.pc_stride, dtype=np.float32)
        uu, vv = np.meshgrid(us, vs)
        self._depth_reproj = ((uu - cx) / fx, (vv - cy) / fy)

    # ── Point cloud ─────────────────────────────────────────────────────────

    def depth_to_pointcloud(self, depth, stamp):
        """Vectorised unprojection using the real depth intrinsics.

        Replaces a per-pixel Python loop (~230k iterations/frame at full res).
        """
        x_over_z, y_over_z = self._depth_reproj
        s = self.pc_stride
        z = depth[::s, ::s].astype(np.float32) * 0.001  # mm -> m

        valid = (z > 0.0) & (z <= self.pc_max_range)
        z = z[valid]
        x = x_over_z[valid] * z
        y = y_over_z[valid] * z

        # Interleave into the xyz float32 layout PointCloud2 expects.
        cloud = np.empty((z.size, 3), dtype=np.float32)
        cloud[:, 0] = x
        cloud[:, 1] = y
        cloud[:, 2] = z

        msg = PointCloud2()
        msg.header.stamp = stamp
        msg.header.frame_id = "global_camera_link"
        msg.height = 1
        msg.width = z.size
        msg.is_dense = True  # invalid points were filtered out above
        msg.is_bigendian = False
        msg.point_step = 12
        msg.row_step = msg.point_step * z.size
        msg.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        msg.data = cloud.tobytes()
        return msg

    # ── Pipeline ────────────────────────────────────────────────────────────

    def run(self):
        pipeline = dai.Pipeline()

        # Color camera
        cam = pipeline.create(dai.node.ColorCamera)
        cam.setBoardSocket(dai.CameraBoardSocket.RGB)
        cam.setResolution(dai.ColorCameraProperties.SensorResolution.THE_1080_P)
        cam.setIspScale(2, 3)  # outputs 1280x720
        cam.setFps(10)

        # Mono cameras for stereo depth
        left = pipeline.create(dai.node.MonoCamera)
        right = pipeline.create(dai.node.MonoCamera)
        left.setBoardSocket(dai.CameraBoardSocket.LEFT)
        right.setBoardSocket(dai.CameraBoardSocket.RIGHT)
        left.setResolution(dai.MonoCameraProperties.SensorResolution.THE_400_P)
        right.setResolution(dai.MonoCameraProperties.SensorResolution.THE_400_P)
        left.setFps(10)
        right.setFps(10)

        # Stereo depth, warped into the colour camera's view.
        stereo = pipeline.create(dai.node.StereoDepth)
        stereo.setDepthAlign(dai.CameraBoardSocket.RGB)
        stereo.setOutputSize(DEPTH_W, DEPTH_H)
        left.out.link(stereo.left)
        right.out.link(stereo.right)

        # Output streams
        rgb_out = pipeline.create(dai.node.XLinkOut)
        depth_out = pipeline.create(dai.node.XLinkOut)
        rgb_out.setStreamName("rgb")
        depth_out.setStreamName("depth")
        cam.isp.link(rgb_out.input)
        stereo.depth.link(depth_out.input)

        with dai.Device(pipeline) as device:
            self.load_intrinsics(device)

            rgb_queue = device.getOutputQueue("rgb", maxSize=4, blocking=False)
            depth_queue = device.getOutputQueue("depth", maxSize=4, blocking=False)
            self.get_logger().info("OAK-D streaming...")

            while rclpy.ok():
                stamp = self.get_clock().now().to_msg()

                # RGB
                rgb_frame = rgb_queue.tryGet()
                if rgb_frame is not None:
                    img = rgb_frame.getCvFrame()
                    msg = self.bridge.cv2_to_imgmsg(img, "bgr8")
                    msg.header.stamp = stamp
                    msg.header.frame_id = "global_camera_link"
                    self.rgb_pub.publish(msg)

                    self.color_info.header.stamp = stamp
                    self.color_info_pub.publish(self.color_info)

                # Depth + PointCloud
                depth_frame = depth_queue.tryGet()
                if depth_frame is not None:
                    depth = depth_frame.getCvFrame().astype(np.uint16)

                    # Depth image
                    msg = self.bridge.cv2_to_imgmsg(depth, "16UC1")
                    msg.header.stamp = stamp
                    msg.header.frame_id = "global_camera_link"
                    self.depth_pub.publish(msg)

                    # Camera info
                    self.depth_info.header.stamp = stamp
                    self.depth_info_pub.publish(self.depth_info)

                    # Point cloud
                    self.pc_pub.publish(self.depth_to_pointcloud(depth, stamp))


def main():
    rclpy.init()
    OakCameraNode()


if __name__ == "__main__":
    main()
