from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='aruco_pose_estimation',
            executable='aruco_node.py',
            name='aruco_detector',
            output='screen',
            parameters=[{
                'image_topic': '/global_camera/global_camera/color/image_raw',
                'camera_info_topic': '/global_camera/global_camera/color/camera_info',
                'depth_topic': '/global_camera/global_camera/depth/image_rect_raw',
                'aruco_dictionary_id': 'DICT_4X4_50',
                'marker_size': 0.2032,
                'marker_id': 8,
                'publish_tf': True,
                'tf_parent_frame': 'global_camera_color_optical_frame',
                'tf_child_frame': 'aruco_marker',
                'use_depth': False,
            }]
        )
    ])
