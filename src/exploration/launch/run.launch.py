from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    share_dir = Path(get_package_share_directory('exploration'))

    localization_config = Path(get_package_share_directory('localization')) / 'config' / 'bridge.yaml'

    avp = LaunchConfiguration('avp')
    fnug = LaunchConfiguration('fnug')
    planning = IfCondition(PythonExpression(["'true' in ('", LaunchConfiguration('baseline'), "', '", fnug, "')"]))
    sim_time = {'use_sim_time': True}
    return LaunchDescription([
        DeclareLaunchArgument('baseline', default_value='false', description='Run the RGB-D baseline planner and PX4 command node'),
        DeclareLaunchArgument('fnug', default_value='false', choices=['true', 'false'], description='Explore unvisited RGB-D gaps with a branch tree'),
        DeclareLaunchArgument('avp', default_value='false', choices=['true', 'false'], description='Refine local navigation viewpoints using RGB-D occlusion'),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='hummingbird_gz_localization_bridge',
            parameters=[{'config_file': str(localization_config)}],
            output='screen',
        ),
        Node(package='localization', executable='gz_pose_tf.py', parameters=[sim_time], output='screen'),
        Node(package='exploration', executable='subgoal', parameters=[sim_time, {'avp': avp, 'fnug': fnug}], condition=planning, output='screen'),
        Node(package='cmd', executable='planning', parameters=[sim_time, {'fnug': fnug, 'avp': avp}], condition=planning, output='screen'),
        Node(
            package='cmd',
            executable='position_cmd',
            parameters=[sim_time],
            condition=planning,
            output='screen',
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='hummingbird_gz_depth_bridge',
            output='screen',
            parameters=[{'config_file': str(share_dir / 'config' / 'bridge.yaml')}],
        ),
        Node(
            package='exploration',
            executable='depth_scan.py',
            parameters=[{'use_sim_time': True}],
            output='screen',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', str(share_dir / 'rviz' / 'depth.rviz')],
            parameters=[{'use_sim_time': True}],
            output='screen',
        ),
    ])
