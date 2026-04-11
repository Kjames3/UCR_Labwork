from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # Robot + MoveIt
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('kinova_gen3_7dof_robotiq_2f_140_moveit_config'),
                    'launch',
                    'robot.launch.py'
                ])
            ]),
            launch_arguments={'robot_ip': '192.168.1.10'}.items()
        ),

        # RealSense camera
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('realsense2_camera'),
                    'launch',
                    'rs_launch.py'
                ])
            ]),
            launch_arguments={
                'camera_name': 'global_camera',
                'camera_namespace': 'global_camera'
            }.items()
        ),

        # Static TF world → global_camera_link
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='static_tf_world_to_camera',
            arguments=['0.5', '0', '0.5', '0', '0', '0', '1', 'world', 'global_camera_link']
        ),

        # ArUco detection
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('my_handeye_config'),
                    'launch',
                    'aruco_detector.launch.py'
                ])
            ])
        ),

        # Bridge to publish TF from /aruco_poses
        Node(
            package='my_handeye_config',
            executable='aruco_tf_bridge',
            name='aruco_tf_bridge',
            output='screen'
        ),

        # easy_handeye2 calibration
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('easy_handeye2'),
                    'launch',
                    'calibrate.launch.py'
                ])
            ]),
            launch_arguments={
                'name': 'gen3_eye_on_base',
                'calibration_type': 'eye_on_base',
                'robot_base_frame': 'base_link',
                'robot_effector_frame': 'end_effector_link',
                'tracking_base_frame': 'global_camera_color_optical_frame',
                'tracking_marker_frame': 'aruco_marker',
                'freehand_robot_movement': 'true'
            }.items()
        )
    ])
