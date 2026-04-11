import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseArray, TransformStamped
from tf2_ros import TransformBroadcaster

class ArucoTfBridge(Node):
    def __init__(self):
        super().__init__('aruco_tf_bridge')
        self.broadcaster = TransformBroadcaster(self)
        self.subscription = self.create_subscription(
            PoseArray,
            '/aruco_poses',
            self.callback,
            10)
        self.get_logger().info('ArUco TF bridge started - converting /aruco_poses to TF')

    def callback(self, msg):
        if msg.poses:
            pose = msg.poses[0]  # first pose = ID 0
            t = TransformStamped()
            t.header.stamp = self.get_clock().now().to_msg()
            t.header.frame_id = 'global_camera_color_optical_frame'
            t.child_frame_id = 'aruco_marker'
            t.transform.translation.x = pose.position.x
            t.transform.translation.y = pose.position.y
            t.transform.translation.z = pose.position.z
            t.transform.rotation = pose.orientation
            self.broadcaster.sendTransform(t)

def main(args=None):
    rclpy.init(args=args)
    node = ArucoTfBridge()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()
