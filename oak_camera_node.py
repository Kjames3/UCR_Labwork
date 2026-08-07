import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, PointCloud2, PointField, CameraInfo
from cv_bridge import CvBridge
import depthai as dai
import numpy as np
import struct


class OakCameraNode(Node):
    def __init__(self):
        super().__init__("oak_camera_node")
        self.bridge = CvBridge()
        self.rgb_pub   = self.create_publisher(Image,        "/global_camera/color/image_raw",  10)
        self.depth_pub = self.create_publisher(Image,        "/global_camera/depth/image_raw",  10)
        self.pc_pub    = self.create_publisher(PointCloud2,  "/global_camera/points",           10)
        self.info_pub  = self.create_publisher(CameraInfo,   "/global_camera/depth/camera_info",10)
        self.get_logger().info("OAK-D Pro Wide started")
        self.run()

    def create_camera_info(self, stamp):
        msg = CameraInfo()
        msg.header.stamp = stamp
        msg.header.frame_id = "global_camera_link"
        msg.width = 640
        msg.height = 400
        msg.k = [615.0, 0.0, 320.0,
                 0.0,   615.0, 200.0,
                 0.0,   0.0,   1.0]
        msg.d = [0.0, 0.0, 0.0, 0.0, 0.0]
        msg.distortion_model = "plumb_bob"
        return msg

    def depth_to_pointcloud(self, depth, stamp):
        fx, fy = 615.0, 615.0
        cx, cy = 320.0, 200.0
        h, w = depth.shape
        points = []
        step = 4  # sample every 4 pixels to save CPU
        for v in range(0, h, step):
            for u in range(0, w, step):
                z = depth[v, u] * 0.001  # mm to meters
                if z == 0 or z > 3.0:
                    continue
                x = (u - cx) * z / fx
                y = (v - cy) * z / fy
                points.append(struct.pack('fff', x, y, z))

        msg = PointCloud2()
        msg.header.stamp = stamp
        msg.header.frame_id = "global_camera_link"
        msg.height = 1
        msg.width = len(points)
        msg.is_dense = False
        msg.is_bigendian = False
        msg.point_step = 12
        msg.row_step = msg.point_step * len(points)
        msg.fields = [
            PointField(name='x', offset=0,  datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4,  datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8,  datatype=PointField.FLOAT32, count=1),
        ]
        msg.data = b''.join(points)
        return msg

    def run(self):
        pipeline = dai.Pipeline()

        # Color camera
        cam = pipeline.create(dai.node.ColorCamera)
        cam.setBoardSocket(dai.CameraBoardSocket.RGB)
        cam.setResolution(dai.ColorCameraProperties.SensorResolution.THE_1080_P)
        cam.setIspScale(2, 3)  # outputs 1280x720
        cam.setFps(10)

        # Mono cameras for stereo depth
        left  = pipeline.create(dai.node.MonoCamera)
        right = pipeline.create(dai.node.MonoCamera)
        left.setBoardSocket(dai.CameraBoardSocket.LEFT)
        right.setBoardSocket(dai.CameraBoardSocket.RIGHT)
        left.setResolution(dai.MonoCameraProperties.SensorResolution.THE_400_P)
        right.setResolution(dai.MonoCameraProperties.SensorResolution.THE_400_P)
        left.setFps(10)
        right.setFps(10)

        # Stereo depth
        stereo = pipeline.create(dai.node.StereoDepth)
        stereo.setDepthAlign(dai.CameraBoardSocket.RGB)
        stereo.setOutputSize(640, 400)
        left.out.link(stereo.left)
        right.out.link(stereo.right)

        # Output streams
        rgb_out   = pipeline.create(dai.node.XLinkOut)
        depth_out = pipeline.create(dai.node.XLinkOut)
        rgb_out.setStreamName("rgb")
        depth_out.setStreamName("depth")
        cam.isp.link(rgb_out.input)
        stereo.depth.link(depth_out.input)

        with dai.Device(pipeline) as device:
            rgb_queue   = device.getOutputQueue("rgb",   maxSize=4, blocking=False)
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
                    self.info_pub.publish(self.create_camera_info(stamp))

                    # Point cloud
                    pc_msg = self.depth_to_pointcloud(depth, stamp)
                    self.pc_pub.publish(pc_msg)


def main():
    rclpy.init()
    OakCameraNode()


if __name__ == "__main__":
    main()
