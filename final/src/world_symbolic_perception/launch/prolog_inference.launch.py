# Created by Antigravity Gemini Neon 4
# Checked and revised 16-12-2026
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_ontology = os.path.join(
        get_package_share_directory('world_symbolic_perception'),
        'ontology',
        'robot_environment.owl',
    )
    return LaunchDescription([
        DeclareLaunchArgument(
            'ontology_file',
            default_value=default_ontology,
            description='Path to the Protégé .owl ontology file (OWL/XML or RDF/XML)',
        ),
        DeclareLaunchArgument(
            'robot_name',
            default_value='tiago',
            description='Name of the robot model in Gazebo and the ontology',
        ),
        DeclareLaunchArgument(
            'proximity_threshold_m',
            default_value='1.5',
            description='Distance threshold (m) for robot proximity inference',
        ),
        DeclareLaunchArgument(
            'inference_period_s',
            default_value='1.0',
            description='Period (s) between runtime Prolog inference cycles',
        ),
        Node(
            package='world_symbolic_perception',
            executable='prolog_inference_node.py',
            name='prolog_inference_node',
            output='screen',
            parameters=[{
                'ontology_file': LaunchConfiguration('ontology_file'),
                'robot_name': LaunchConfiguration('robot_name'),
                'proximity_threshold_m': LaunchConfiguration('proximity_threshold_m'),
                'inference_period_s': LaunchConfiguration('inference_period_s'),
            }],
        ),
    ])
