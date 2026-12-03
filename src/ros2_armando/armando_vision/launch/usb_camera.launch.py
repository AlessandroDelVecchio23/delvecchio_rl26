"""Launch della webcam USB con usb_cam (ROS 2).

Esempio:
  ros2 launch armando_vision usb_camera.launch.py video_device:=/dev/video2

Topic pubblicati (con namespace di default "camera"):
  /camera/image_raw
  /camera/camera_info
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    args = [
        DeclareLaunchArgument('namespace', default_value='camera'),
        DeclareLaunchArgument('video_device', default_value='/dev/video2'),
        DeclareLaunchArgument('pixel_format', default_value='mjpeg2rgb',
                              description='mjpeg2rgb, yuyv, uyvy, mono8, ... '
                                          '(lista: pixel_format:=test)'),
        DeclareLaunchArgument('image_width', default_value='640'),
        DeclareLaunchArgument('image_height', default_value='480'),
        DeclareLaunchArgument('framerate', default_value='30.0'),
        DeclareLaunchArgument('frame_id', default_value='camera_optical_frame'),
        # Deve coincidere con il campo camera_name nel file di calibrazione
        DeclareLaunchArgument('camera_name', default_value='usb_camera'),
        # Prefisso obbligatorio: file:///percorso/assoluto.yaml oppure package://pkg/file.yaml
        # Vuoto = camera non calibrata (camera_info con matrici a zero)
        DeclareLaunchArgument('camera_info_url', default_value=''),
    ]

    ns = LaunchConfiguration('namespace')

    camera_node = Node(
        package='usb_cam',
        executable='usb_cam_node_exe',
        name='usb_cam',
        namespace=ns,
        output='screen',
        parameters=[{
            'video_device': LaunchConfiguration('video_device'),
            'pixel_format': LaunchConfiguration('pixel_format'),
            'image_width': ParameterValue(LaunchConfiguration('image_width'), value_type=int),
            'image_height': ParameterValue(LaunchConfiguration('image_height'), value_type=int),
            'framerate': ParameterValue(LaunchConfiguration('framerate'), value_type=float),
            'io_method': 'mmap',
            'frame_id': LaunchConfiguration('frame_id'),
            'camera_name': LaunchConfiguration('camera_name'),
            'camera_info_url': LaunchConfiguration('camera_info_url'),
            # Controlli immagine: -1 = lascia il valore della camera
            'brightness': -1,
            'contrast': -1,
            'saturation': -1,
            'sharpness': -1,
            'gain': -1,
            'auto_white_balance': True,
            'autoexposure': True,
            'autofocus': False,
        }],
    )


    return LaunchDescription(args + [camera_node])