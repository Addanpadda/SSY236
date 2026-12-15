from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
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
                'robot_name': LaunchConfiguration('robot_name'),
                'proximity_threshold_m': LaunchConfiguration('proximity_threshold_m'),
                'inference_period_s': LaunchConfiguration('inference_period_s'),
            }],
        ),
    ])
