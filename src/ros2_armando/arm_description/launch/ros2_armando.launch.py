from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.substitutions import FindPackageShare
import os
from ament_index_python.packages import get_package_share_directory
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
)
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit
import xacro
from launch.conditions import IfCondition, UnlessCondition


def generate_launch_description():
    
    declared_arguments = []
    
    declared_arguments.append(DeclareLaunchArgument(
            'use_hardware', #name of the argument
            default_value='0',
            description="Select '0' to test the code in simulation; select '1' to test the code on the hardware.",
        )
    )
    
    use_hardware = LaunchConfiguration("use_hardware")

    arm_description_path = os.path.join(
        get_package_share_directory('arm_description'))

    xacro_path = os.path.join(arm_description_path, "urdf", "arm.urdf.xacro")

    rviz_config = os.path.join(arm_description_path, "config", "rviz", "standing.rviz")

    robot_description_arm_xacro = {"robot_description": Command(['xacro ', xacro_path])}  
    
    sim_config = os.path.join(
        get_package_share_directory('kdl_arm_dynamixel'),
        'config',
        'initial_sim_positions.yaml'
        )
    
    nodes_to_start = []
    
    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="both",
        parameters=[robot_description_arm_xacro,
                    {"use_sim_time": True},
            ],
        remappings=[
            ('/joint_states', '/joint_command'),
        ]
    )
    
    init_sim_node = Node(
        package="kdl_arm_dynamixel",
        executable="initialize_sim_position",
        name="initial_pos_publisher",
        output="log",
        parameters = [sim_config],
        condition=IfCondition(PythonExpression([use_hardware, ' == 0']))
    )
    
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        arguments=["-d", rviz_config],
    )
    
    arm_node = Node(
        package="kdl_arm_dynamixel",
        executable="ros2_armando",
        name="ros2_armando",
        output="both",
    )
    
    sdk_node = Node(
        package="dynamixel_sdk_examples",
        executable="read_write_node",
        name="read_write_node",
        output="log",
        condition=IfCondition(PythonExpression([use_hardware, ' == 1']))
    )
    
    nodes_to_start = [
        robot_state_publisher_node,  
        rviz_node,
        arm_node,
        sdk_node,
        init_sim_node
    ]
        
    return LaunchDescription(declared_arguments + nodes_to_start) 
