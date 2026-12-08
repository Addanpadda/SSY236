from dataclasses import dataclass

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_pal.arg_utils import LaunchArgumentsBase
from launch_pal.include_utils import include_scoped_launch_py_description
from launch_pal.robot_arguments import CommonArgs
from launch_ros.actions import Node
from tiago_description.launch_arguments import TiagoArgs


@dataclass(frozen=True)
class LaunchArguments(LaunchArgumentsBase):
    world_name: DeclareLaunchArgument = CommonArgs.world_name
    slam: DeclareLaunchArgument = CommonArgs.slam
    use_sim_time: DeclareLaunchArgument = CommonArgs.use_sim_time
    rviz: DeclareLaunchArgument = CommonArgs.rviz
    base_type: DeclareLaunchArgument = TiagoArgs.base_type


def generate_launch_description():
    """Builds the public simulation navigation, SLAM, RViz, and 3D scan projector launch description."""
    ld = LaunchDescription()
    launch_arguments = LaunchArguments()
    launch_arguments.add_to_launch_description(ld)
    declare_actions(ld, launch_arguments)
    return ld


def declare_actions(launch_description: LaunchDescription, launch_args: LaunchArguments):
    """Registers the 3D stationary-obstacle scan projector together with Nav2, SLAM, and RViz."""
    nav_params_3d = PathJoinSubstitution([
        get_package_share_directory('tiago_the_explorer'),
        'config',
        'nav_public_sim_3d.yaml',
    ])

    scan_projector = Node(
        package='tiago_the_explorer',
        executable='scan_3d_projector',
        name='scan_3d_projector',
        output='screen',
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
    )
    launch_description.add_action(scan_projector)

    navigation = include_scoped_launch_py_description(
        pkg_name='nav2_bringup',
        paths=['launch', 'navigation_launch.py'],
        launch_arguments={
            'params_file': nav_params_3d,
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'base_type': launch_args.base_type,
        },
    )
    launch_description.add_action(navigation)

    localization = include_scoped_launch_py_description(
        pkg_name='nav2_bringup',
        paths=['launch', 'localization_launch.py'],
        launch_arguments={
            'params_file': nav_params_3d,
            'map': PathJoinSubstitution([
                get_package_share_directory('pal_maps'),
                'maps',
                LaunchConfiguration('world_name'),
                'map.yaml',
            ]),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'world_name': LaunchConfiguration('world_name'),
            'base_type': launch_args.base_type,
        },
        condition=UnlessCondition(LaunchConfiguration('slam')),
    )
    launch_description.add_action(localization)

    slam = include_scoped_launch_py_description(
        pkg_name='nav2_bringup',
        paths=['launch', 'slam_launch.py'],
        launch_arguments={
            'params_file': nav_params_3d,
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'base_type': launch_args.base_type,
        },
        condition=IfCondition(LaunchConfiguration('slam')),
    )
    launch_description.add_action(slam)

    rviz = include_scoped_launch_py_description(
        pkg_name='nav2_bringup',
        paths=['launch', 'rviz_launch.py'],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )
    launch_description.add_action(rviz)
