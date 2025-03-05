from launch import LaunchDescription
from launch_ros.actions import Node
import os
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import Command
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # Joint State Broadcaster
    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager",
            "/controller_manager"
        ],
        parameters=[{'use_sim_time': True}]
    )

    # Velocity Controller
    simple_velocity_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "simple_velocity_controller",
            "--controller-manager",
            "/controller_manager"
        ],
        parameters=[{'use_sim_time': True}]
    )

    # Position Controller
    simple_position_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "simple_position_controller",
            "--controller-manager",
            "/controller_manager"
        ],
        parameters=[{'use_sim_time': True}]
    )

    return LaunchDescription([
        joint_state_broadcaster_spawner,
        simple_velocity_controller_spawner,
        simple_position_controller_spawner
    ])
