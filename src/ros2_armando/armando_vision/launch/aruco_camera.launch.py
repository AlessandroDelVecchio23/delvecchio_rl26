"""Avvia la camera USB e il riconoscimento di un singolo marker ArUco."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    args = [
        DeclareLaunchArgument('video_device', default_value='/dev/video2'),
        DeclareLaunchArgument('pixel_format', default_value='mjpeg2rgb'),
        DeclareLaunchArgument('image_width', default_value='640'),
        DeclareLaunchArgument('image_height', default_value='480'),
        DeclareLaunchArgument('framerate', default_value='10.0'),
        DeclareLaunchArgument('frame_id', default_value='camera_optical_frame'),
        DeclareLaunchArgument('camera_name', default_value='usb_camera'),
        DeclareLaunchArgument('camera_info_url', default_value='file:///home/user/ros2_ws/src/ros2_armando/armando_vision/config/usb_camera.yaml'),
        DeclareLaunchArgument(
            'marker_id',
            default_value='23',
            description='ID del marker ArUco da riconoscere.',
        ),
        DeclareLaunchArgument(
            'marker_size',
            default_value='0.1',
            description='Lato del marker in metri.',
        ),
        DeclareLaunchArgument(
            'marker_frame',
            default_value='aruco_marker_frame',
            description='Frame TF associato al marker.',
        ),
    ]

    camera_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('armando_vision'),
                'launch',
                'usb_camera.launch.py',
            ])
        ),
        launch_arguments={
            'namespace': 'camera',
            'video_device': LaunchConfiguration('video_device'),
            'pixel_format': LaunchConfiguration('pixel_format'),
            'image_width': LaunchConfiguration('image_width'),
            'image_height': LaunchConfiguration('image_height'),
            'framerate': LaunchConfiguration('framerate'),
            'frame_id': LaunchConfiguration('frame_id'),
            'camera_name': LaunchConfiguration('camera_name'),
            'camera_info_url': LaunchConfiguration('camera_info_url'),
        }.items(),
    )

    aruco_node = Node(
        package='aruco_ros',
        executable='single',
        name='aruco_single',
        output='screen',
        parameters=[{
            'image_is_rectified': False,
            'marker_id': ParameterValue(
                LaunchConfiguration('marker_id'), value_type=int
            ),
            'marker_size': ParameterValue(
                LaunchConfiguration('marker_size'), value_type=float
            ),
            'reference_frame': '',
            'camera_frame': LaunchConfiguration('frame_id'),
            'marker_frame': LaunchConfiguration('marker_frame'),
        }],
        remappings=[
            ('/image', '/camera/image_raw'),
            ('/camera_info', '/camera/camera_info'),
        ],
    )

    return LaunchDescription(args + [camera_launch, aruco_node])
