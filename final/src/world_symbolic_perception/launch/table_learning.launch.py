from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    args = [
        DeclareLaunchArgument('output_dir', default_value='~/.ros/table_learning',
                              description='Where the node writes its dataset, tree and online evaluation'),
        DeclareLaunchArgument('load_dataset', default_value='false',
                              description='Start from the samples a previous run saved in output_dir'),
        DeclareLaunchArgument('label_period_s', default_value='1.0',
                              description='Take a labelled camera frame at most this often (sim time, s)'),
    ]
    node = Node(
        package='world_symbolic_perception',
        executable='table_learning_node.py',
        name='table_learning_node',
        output='screen',
        parameters=[{
            # Camera stamps are sim time; the robot pose history must use the same clock
            'use_sim_time': True,
            'output_dir': LaunchConfiguration('output_dir'),
            'load_dataset': LaunchConfiguration('load_dataset'),
            'label_period_s': LaunchConfiguration('label_period_s'),
        }],
    )
    return LaunchDescription(args + [node])
